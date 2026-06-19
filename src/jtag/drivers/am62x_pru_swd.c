// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * AM62x PRU SWD adapter driver — swd_driver interface, swd transport
 *
 * The PRU firmware executes complete SWD bit-level transactions (with
 * built-in WAIT retry). This driver implements swd_driver, translating
 * each call into a mailbox command to the PRU.
 *
 * Each mailbox command = one complete SWD operation (synchronous).
 *
 * PRU DRAM: ARM phys 0x30040000 (DTS dram0, 8KB)
 * Mailbox:   PRU local 0x1C00 → ARM phys 0x30041C00
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <jtag/adapter.h>
#include <jtag/swd.h>
#include <jtag/interface.h>
#include <transport/transport.h>
#include <helper/time_support.h>

#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

#define PRU_DRAM_BASE     0x30040000   /* PRU0 IRAM, in /proc/iomem */
#define PRU_DRAM_SIZE     0x2000       /* 16KB */
#define MAILBOX_OFFSET    0x1000       /* 12KB in, above ~1.3KB code */

/* Mailbox word offsets from mailbox base */
enum { MB_CMD=0, MB_PARAM=1, MB_WDATA=2, MB_RESV=3,
       MB_RDATA=4, MB_ACK=5, MB_STATUS=6, MB_SPEED=7,
       MB_RDBUFF=9, MB_FLAGS=10, MB_DOORBELL=16 };

/* Commands matching PRU firmware (main.asm) */
#define CMD_SWD_READ   1
#define CMD_SWD_WRITE  2
#define CMD_LINE_RESET 3
#define CMD_JTAG_SWD   4
#define CMD_IDLE       5
#define CMD_ABORT      6
#define CMD_CONNECT    7
#define CMD_BATCH       8
#define BATCH_MAX        290  /* 3 words/sub-cmd, uses free DRAM 0x1100-0x1EFF (~3.5KB) */
/* Note: SWITCH seq uses separate CMD_LR / CMD_J2S */

#define ACK_OK    1
#define ACK_WAIT  2
#define ACK_FAULT 4

#define PRU_TIMEOUT_MS  200

static volatile uint32_t *pru_dram;
static volatile uint32_t *mb;
static int dev_mem_fd = -1;
static uint32_t db_seq;
static int queued_retval = ERROR_OK;
static int speed_coeff = 55000, speed_offset;
static unsigned int jtag_delay = 55;

/* Batch: buffer commands into seq_buf (3 words each), flush via CMD_BATCH */
static uint32_t batch_cnt;
static uint32_t *batch_ptr[BATCH_MAX];  /* return pointers for reads */

/* ---- mailbox ---- */
static int pru_cmd(uint32_t cmd, uint32_t param, uint32_t wdata)
{
    if (!mb) return ERROR_FAIL;
    mb[MB_CMD]   = cmd;
    mb[MB_PARAM] = param;
    mb[MB_WDATA] = wdata;
    if (++db_seq == 0) db_seq = 1;
    mb[MB_DOORBELL] = db_seq;
    /* PRU DRAM is Normal Non-cacheable: stores are observed in program
     * order by all inner-shareable observers.  Compiler barrier only —
     * no hardware DMB needed (saves ~25ns per doorbell). */
    __asm__ volatile("" ::: "memory");

    /* Fast-poll without syscall for first ~100us, then check timeout */
    for (int fast = 0; fast < 100000; fast++) {
        if (mb[MB_DOORBELL] == 0)
            return (mb[MB_STATUS] == 0) ? ERROR_OK : ERROR_FAIL;
    }
    /* Slow path with timeout */
    int64_t dl = timeval_ms() + PRU_TIMEOUT_MS;
    while (mb[MB_DOORBELL] != 0)
        if (timeval_ms() >= dl) {
            LOG_ERROR("PRU cmd %" PRIu32 " timeout", cmd);
            return ERROR_TIMEOUT_REACHED;
        }
    return (mb[MB_STATUS] == 0) ? ERROR_OK : ERROR_FAIL;
}

/* ---- batch ---- */
static void batch_add(uint32_t type, uint32_t a1, uint32_t a2, uint32_t *rp)
{
    if (batch_cnt >= BATCH_MAX) return;
    uint32_t off = 17 + batch_cnt * 3;
    mb[off] = type; mb[off + 1] = a1; mb[off + 2] = a2;
    batch_ptr[batch_cnt] = rp;
    batch_cnt++;
}
static void batch_flush(void)
{
    if (batch_cnt == 0) return;
    if (pru_cmd(CMD_BATCH, batch_cnt, 0) == ERROR_OK) {
        for (uint32_t i = 0; i < batch_cnt; i++) {
            uint32_t off = 17 + i * 3;
            if (batch_ptr[i]) *batch_ptr[i] = mb[off];
        }
    }
    batch_cnt = 0;
}

/* ---- swd_driver ---- */
static int pru_swd_init(void) { return ERROR_OK; }

static int pru_swd_switch_seq(enum swd_special_seq seq)
{
    if (queued_retval != ERROR_OK) return queued_retval;
    uint32_t cmd = 0;
    switch (seq) {
    case LINE_RESET:     cmd = CMD_LINE_RESET; break;
    case JTAG_TO_SWD:   cmd = CMD_JTAG_SWD;   break;
    default: return ERROR_FAIL;
    }
    int ret = pru_cmd(cmd, 0, 0);
    if (ret != ERROR_OK) queued_retval = ret;
    return ret;
}


static void pru_swd_read_reg(uint8_t cmd, uint32_t *value, uint32_t ap_delay)
{
    if (queued_retval != ERROR_OK)
        return;
    cmd |= SWD_CMD_START | SWD_CMD_PARK;

    /* Use cached RDBUFF if available */
    if (!(cmd & SWD_CMD_APNDP) && ((cmd >> 3) & 3) == 3 && (mb[MB_FLAGS] & 1)) {
        if (value) *value = mb[MB_RDBUFF];
        mb[MB_FLAGS] = 0;
        return;
    }

    /* RDBUFF reads must go immediately (flush batch first) */
    if (!(cmd & SWD_CMD_APNDP) && ((cmd >> 3) & 3) == 3) {
        batch_flush();
        int ret = pru_cmd(CMD_SWD_READ, cmd, ap_delay);
        if (ret == ERROR_OK) { if (value) *value = mb[MB_RDATA]; return; }
        queued_retval = swd_ack_to_error_code((uint8_t)(mb[MB_ACK] & 0x7));
        return;
    }

    /* Batch all other reads — flush and restart when full */
    if (batch_cnt >= BATCH_MAX)
        batch_flush();
    batch_add(CMD_SWD_READ, cmd, ap_delay, value);
}

static void pru_swd_write_reg(uint8_t cmd, uint32_t value, uint32_t ap_delay)
{
    if (queued_retval != ERROR_OK) return;
    batch_flush();  /* flush pending reads before write (write changes AP state) */
    cmd |= SWD_CMD_START | SWD_CMD_PARK;
    int ret = pru_cmd(CMD_SWD_WRITE, cmd, value);
    if (ret != ERROR_OK && swd_cmd_returns_ack(cmd))
        queued_retval = swd_ack_to_error_code((uint8_t)(mb[MB_ACK] & 0x7));
}

static int pru_swd_run(void)
{
    batch_flush();  /* flush pending reads */
    pru_cmd(CMD_IDLE, 8, 0);
    int ret = queued_retval;
    queued_retval = ERROR_OK;
    return ret;
}

static const struct swd_driver pru_swd_ops = {
    .init = pru_swd_init,
    .switch_seq = pru_swd_switch_seq,
    .read_reg = pru_swd_read_reg,
    .write_reg = pru_swd_write_reg,
    .run = pru_swd_run,
};

/* ---- speed ---- */
static int am62x_khz(int khz, int *s) {
    if (!khz) return ERROR_FAIL;
    *s = DIV_ROUND_UP(speed_coeff, khz) - speed_offset;
    if (*s < 1) *s = 1;
    return ERROR_OK;
}
static int am62x_speed_div(int speed, int *khz) {
    int d = speed + speed_offset; if (!d) d = 1;
    *khz = (speed_coeff + d/2) / d;
    return ERROR_OK;
}
static int am62x_speed(int speed) {
    jtag_delay = speed;
    if (mb) mb[MB_SPEED] = speed;
    return ERROR_OK;
}

/* ---- adapter ---- */
static int check_pru(void)
{
    FILE *fp = fopen("/sys/class/remoteproc/remoteproc1/state", "r");
    if (!fp) { LOG_ERROR("no remoteproc state"); return ERROR_FAIL; }
    char s[16]; if (!fgets(s, sizeof(s), fp)) { fclose(fp); return ERROR_FAIL; }
    fclose(fp); s[strcspn(s, "\n")] = 0;
    if (strcmp(s, "running")) { LOG_ERROR("PRU state=%s", s); return ERROR_FAIL; }
    return ERROR_OK;
}

static int am62x_init(void)
{
    LOG_INFO("AM62x PRU SWD driver");
    if (!transport_is_swd()) { LOG_ERROR("use 'transport select swd'"); return ERROR_FAIL; }
    if (check_pru()) return ERROR_FAIL;

    dev_mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (dev_mem_fd < 0) { LOG_ERROR("open /dev/mem: %s", strerror(errno)); return ERROR_FAIL; }

    pru_dram = mmap(NULL, PRU_DRAM_SIZE, PROT_READ|PROT_WRITE, MAP_SHARED,
                    dev_mem_fd, PRU_DRAM_BASE);
    if (pru_dram == MAP_FAILED) {
        LOG_ERROR("mmap PRU DRAM: %s", strerror(errno));
        close(dev_mem_fd); return ERROR_FAIL;
    }
    mb = pru_dram + MAILBOX_OFFSET/sizeof(uint32_t);
    mb[MB_DOORBELL] = 0;
    mb[MB_SPEED] = jtag_delay;
    db_seq = 1;
    __asm__ volatile("dmb ishst" ::: "memory");
    LOG_INFO("PRU DRAM mailbox at phys 0x%08x", PRU_DRAM_BASE + MAILBOX_OFFSET);
    return ERROR_OK;
}

static int am62x_quit(void)
{
    if (pru_dram && pru_dram != MAP_FAILED) {
        munmap((void*)pru_dram, PRU_DRAM_SIZE); pru_dram = NULL; mb = NULL;
    }
    if (dev_mem_fd >= 0) { close(dev_mem_fd); dev_mem_fd = -1; }
    return ERROR_OK;
}
static int am62x_reset(int t, int s) { return ERROR_OK; }

/* ---- tcl ---- */
COMMAND_HANDLER(am62x_speed_coeffs) {
    if (CMD_ARGC == 2) {
        COMMAND_PARSE_NUMBER(int, CMD_ARGV[0], speed_coeff);
        COMMAND_PARSE_NUMBER(int, CMD_ARGV[1], speed_offset);
    }
    command_print(CMD, "coeff=%d offset=%d", speed_coeff, speed_offset);
    return ERROR_OK;
}
static const struct command_registration am62x_sub[] = {
    { .name="speed_coeffs", .handler=am62x_speed_coeffs, .mode=COMMAND_CONFIG,
      .help="SPEED_COEFF SPEED_OFFSET", .usage="[c o]" },
    COMMAND_REGISTRATION_DONE
};
static const struct command_registration am62x_cmds[] = {
    { .name="am62x_pru_swd", .mode=COMMAND_ANY, .chain=am62x_sub,
      .help="AM62x PRU SWD config", .usage="" },
    COMMAND_REGISTRATION_DONE
};

static const char *const am62x_transports[] = { "swd", NULL };
struct adapter_driver am62x_pru_swd_adapter_driver = {
    .name = "am62x_pru_swd",
    .transports = am62x_transports,
    .commands = am62x_cmds,
    .init = am62x_init,
    .quit = am62x_quit,
    .reset = am62x_reset,
    .speed = am62x_speed,
    .khz = am62x_khz,
    .speed_div = am62x_speed_div,
    .swd_ops = &pru_swd_ops,
};
