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
#define BATCH_MAX        240  /* 2*240=480 words/area; 2 areas=960 < 1007 avail */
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
static unsigned int fast_poll_iters = 100000;  /* auto-calibrated at init */

/* Batch: double-buffered async pipeline.
 * batch_add writes to area[cur].  batch_submit fires CMD_BATCH with the area's
 * word offset as MB_WDATA (PRU reads/writes there in-place), then swaps to the
 * other area so the next batch_add doesn't clobber in-flight data.
 * batch_collect drains results from the in-flight area. */
#define BATCH_AREA    (BATCH_MAX * 2)
#define BATCH_BASE_A  17
#define BATCH_BASE_B  (BATCH_BASE_A + BATCH_AREA)

static uint32_t batch_cnt;
static uint32_t batch_off = BATCH_BASE_A;
static uint32_t *batch_ptr[BATCH_MAX];
static int batch_has_write;
static uint32_t pending_cnt;
static uint32_t pending_off;
static uint32_t *pending_ptr[BATCH_MAX];
static int idle_pending;  /* CMD_IDLE submitted but not yet collected */

/* ---- mailbox ---- */
static void pru_submit(uint32_t cmd, uint32_t param, uint32_t wdata)
{
    mb[MB_WDATA] = wdata;
    if (++db_seq == 0) db_seq = 1;
    mb[MB_CMD]   = cmd;
    mb[MB_PARAM] = param;
    __asm__ volatile("" ::: "memory");
    mb[MB_DOORBELL] = db_seq;
    __asm__ volatile("" ::: "memory");
}
static int pru_collect(uint32_t cmd)
{
    if (!mb) return ERROR_FAIL;
    for (unsigned int fast = 0; fast < fast_poll_iters; fast++) {
        if (mb[MB_DOORBELL] == 0)
            return (mb[MB_STATUS] == 0) ? ERROR_OK : ERROR_FAIL;
    }
    int64_t dl = timeval_ms() + PRU_TIMEOUT_MS;
    unsigned int slow = 0;
    while (mb[MB_DOORBELL] != 0) {
        if (++slow > 5000) { slow = 0;
            if (timeval_ms() >= dl) {
                LOG_ERROR("PRU cmd %" PRIu32 " timeout", cmd);
                return ERROR_TIMEOUT_REACHED;
            }
        }
    }
    return (mb[MB_STATUS] == 0) ? ERROR_OK : ERROR_FAIL;
}
static void drain_idle(void)
{
    if (!idle_pending) return;
    pru_collect(CMD_IDLE);
    idle_pending = 0;
}
static int pru_cmd(uint32_t cmd, uint32_t param, uint32_t wdata)
{
    drain_idle();
    pru_submit(cmd, param, wdata);
    return pru_collect(cmd);
}

/* ---- batch ---- */
static void batch_collect(void);  /* forward */
static void batch_add(uint32_t type, uint32_t a1, uint32_t a2, uint32_t *rp)
{
    if (batch_cnt >= BATCH_MAX) return;
    /* Packed: [type:8][arg1:24] | [arg2:32] — 2 words per sub-command */
    mb[batch_off]     = (type & 0xFF) | ((a1 & 0xFFFFFF) << 8);
    mb[batch_off + 1] = a2;
    batch_ptr[batch_cnt] = rp;
    batch_cnt++;
    batch_off += 2;
}
static void batch_submit(void)
{
    if (batch_cnt == 0) return;
    if (pending_cnt) batch_collect();  /* drain previous in-flight batch */

    pending_cnt = batch_cnt;
    pending_off = batch_off - batch_cnt * 2;  /* start of current area */
    for (uint32_t i = 0; i < batch_cnt; i++)
        pending_ptr[i] = batch_ptr[i];

    /* Toggle to other area BEFORE firing, so next batch_add is safe */
    batch_off = (pending_off == BATCH_BASE_A) ? BATCH_BASE_B : BATCH_BASE_A;
    batch_cnt = 0;
    batch_has_write = 0;

    /* PRU reads batch data from mb[pending_off] (passed as wdata) */
    pru_submit(CMD_BATCH, pending_cnt, pending_off);
}
static void batch_collect(void)
{
    if (pending_cnt == 0) return;
    int rc = pru_collect(CMD_BATCH);
    if (rc == ERROR_OK) {
        uint32_t off = pending_off;
        for (uint32_t i = 0; i < pending_cnt; i++) {
            uint32_t ack = mb[off + 1];
            if (pending_ptr[i]) {
                *pending_ptr[i] = mb[off];     /* read: store rdata */
            } else if (ack != ACK_OK) {
                if (queued_retval == ERROR_OK)
                    queued_retval = swd_ack_to_error_code((uint8_t)(ack & 0x7));
            }
            off += 2;
        }
    }
    pending_cnt = 0;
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

    /* RDBUFF reads must go immediately (drain batch synchronously) */
    if (!(cmd & SWD_CMD_APNDP) && ((cmd >> 3) & 3) == 3) {
        if (batch_cnt) { batch_submit(); batch_collect(); }
        else if (pending_cnt) batch_collect();
        int ret = pru_cmd(CMD_SWD_READ, cmd, ap_delay);
        if (ret == ERROR_OK) { if (value) *value = mb[MB_RDATA]; return; }
        queued_retval = swd_ack_to_error_code((uint8_t)(mb[MB_ACK] & 0x7));
        return;
    }

    /* Batch all other reads — flush writes first (async fire-and-forget), then add */
    if (batch_has_write)
        batch_submit();
    if (batch_cnt >= BATCH_MAX)
        batch_submit();
    batch_add(CMD_SWD_READ, cmd, ap_delay, value);
}

static void pru_swd_write_reg(uint8_t cmd, uint32_t value, uint32_t ap_delay)
{
    if (queued_retval != ERROR_OK) return;
    cmd |= SWD_CMD_START | SWD_CMD_PARK;
    /* Batch writes together — flushed before next read or when full */
    if (batch_cnt >= BATCH_MAX)
        batch_submit();
    batch_add(CMD_SWD_WRITE, cmd, value, NULL);
    batch_has_write = 1;
}

static int pru_swd_run(void)
{
    drain_idle();
    if (batch_cnt) batch_submit();  /* fire reads, drains writes first */
    batch_collect();                /* collect pending results */
    pru_cmd(CMD_IDLE, 8, 0);       /* sync idle for testing */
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
    if (*s < 0) *s = 0;  /* r18=0 → DELAY becomes 2-cycle nop */
    return ERROR_OK;
}
static int am62x_speed_div(int speed, int *khz) {
    int d = speed + speed_offset;
    if (!d) { *khz = 0; return ERROR_OK; }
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
    mb[MB_CMD] = 0;
    mb[MB_STATUS] = 0;
    mb[MB_FLAGS] = 0;    /* clear stale RDBUFF cache */
    mb[MB_RDBUFF] = 0;
    mb[MB_SPEED] = jtag_delay;
    db_seq = 1;
    __asm__ volatile("dmb ishst" ::: "memory");

    /* Auto-calibrate fast-poll threshold via a single idle round-trip */
    {
        unsigned int n;
        mb[MB_CMD] = CMD_IDLE;  mb[MB_PARAM] = 0;
        if (++db_seq == 0) db_seq = 1;
        mb[MB_DOORBELL] = db_seq;
        for (n = 0; mb[MB_DOORBELL] != 0; n++) {}
        fast_poll_iters = n * 4;
        if (fast_poll_iters < 1000)   fast_poll_iters = 1000;
        if (fast_poll_iters > 500000) fast_poll_iters = 500000;
        LOG_INFO("Fast-poll calibrated: %u iterations", fast_poll_iters);
    }

    LOG_INFO("PRU DRAM mailbox at phys 0x%08x", PRU_DRAM_BASE + MAILBOX_OFFSET);
    return ERROR_OK;
}

static int am62x_quit(void)
{
    drain_idle();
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
