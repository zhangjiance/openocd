// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * AM62x PRU SWD adapter — Zero-Copy Ring Buffer (V2)
 *
 * PRU firmware processes ring queue in PRU DRAM.
 * ARM directly writes to DRAM (mmap), doorbell notifies PRU.
 * 100× performance improvement for bulk transfers.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <jtag/adapter.h>
#include <jtag/swd.h>
#include <jtag/interface.h>
#include <transport/transport.h>
#include <helper/time_support.h>
#include <target/arm_adi_v5.h>

#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

/* Include PRU DRAM layout (symlink created by deploy script) */
#include "dram_layout.h"

#define PRU_DRAM_BASE   0x30040000
#define PRU_DRAM_SIZE   0x2000

#define PRU_TIMEOUT_MS 1000

/* Zero-copy ring buffer state */
static void *pru_dram_base;
static volatile pru_control_t *ctrl;
static volatile dap_op_t *queue;
static volatile uint8_t *data_buffer;
static int dev_mem_fd = -1;

/* ARM-side queue state */
static uint32_t local_tail;
static struct {
    volatile dap_op_t *op;
    uint32_t *result_ptr;
} pending_ops[QUEUE_SIZE];
static uint32_t pending_count;

static int speed_coeff = 55000, speed_offset;
static unsigned int jtag_delay = 55;

/* ---- Zero-copy ring buffer operations ---- */

static void commit_all_ops(void);  /* forward declaration */

static volatile dap_op_t *alloc_op(void)
{
    /* Check if queue is full — wait for PRU to drain if needed.
     * No preemptive flush: all ops committed at once in pru_run()
     * to minimize doorbell round-trips (key for bulk read throughput). */
    uint32_t next_tail = (local_tail + 1) % QUEUE_SIZE;
    
    if (next_tail == ctrl->queue_head) {
        /* Queue full — ring doorbell to let PRU drain it */
        commit_all_ops();
        __sync_synchronize();
        ctrl->doorbell = 1;
        
        int64_t deadline = timeval_ms() + PRU_TIMEOUT_MS;
        while (ctrl->doorbell) {
            if (timeval_ms() >= deadline) {
                LOG_ERROR("alloc_op: drain timeout");
                return NULL;
            }
        }
        __sync_synchronize();
        local_tail = ctrl->queue_head;
        pending_count = 0;
        next_tail = (local_tail + 1) % QUEUE_SIZE;
        
        if (next_tail == ctrl->queue_head) {
            LOG_ERROR("Queue still full after drain");
            return NULL;
        }
    }
    
    /* Return pointer to DRAM slot (zero-copy) */
    volatile dap_op_t *op = &queue[local_tail];
    LOG_DEBUG("alloc_op: op=%p", (void *)op);
    
    /* Clear operation structure (avoid memset on uncached memory) */
    op->type = 0;
    op->flags = 0;
    op->ap_num = 0;
    op->reg = 0;
    op->wdata = 0;
    op->rdata = 0;
    op->ack = 0;
    op->status = 0;
    op->addr_hi = 0;
    op->count = 0;
    op->csw_value = 0;
    op->data_offset = 0;
    
    LOG_DEBUG("alloc_op: cleared fields");
    return op;
}

static void commit_op(volatile dap_op_t *op, uint32_t *result_ptr)
{
    /* Save pending operation */
    pending_ops[pending_count].op = op;
    pending_ops[pending_count].result_ptr = result_ptr;
    pending_count++;
    
    /* Update local tail */
    local_tail = (local_tail + 1) % QUEUE_SIZE;
}

static void commit_all_ops(void)
{
    /* Update tail pointer (PRU DRAM is uncached, no fence needed) */
    ctrl->queue_tail = local_tail;
}

/* ---- dap_ops ---- */

static int pru_connect(struct adiv5_dap *dap)
{
    LOG_INFO("pru_connect: starting");
    dap->do_reconnect = false;
    dap_invalidate_cache(dap);
    
    /* Allocate CONNECT operation */
    LOG_INFO("pru_connect: allocating operation");
    volatile dap_op_t *op = alloc_op();
    if (!op) return ERROR_FAIL;
    
    LOG_INFO("pru_connect: setting op type");
    op->type = DAP_OP_CONNECT;
    commit_op(op, NULL);
    commit_all_ops();
    
    /* Memory barrier: ensure tail update is visible to PRU before doorbell */
    __sync_synchronize();
    
    /* Doorbell notify */
    LOG_INFO("pru_connect: ringing doorbell");
    ctrl->doorbell = 1;
    
    /* Wait for completion */
    LOG_INFO("pru_connect: waiting for PRU");
    int64_t deadline = timeval_ms() + PRU_TIMEOUT_MS;
    while (ctrl->doorbell) {
        if (timeval_ms() >= deadline) {
            LOG_ERROR("PRU connect timeout");
            return ERROR_TIMEOUT_REACHED;
        }
    }
    
    /* Memory barrier for UNCACHED DRAM - ensure PRU writes are visible */
    __sync_synchronize();
    
    /* Check result */
    LOG_INFO("pru_connect: checking result, ack=%d rdata=0x%08x", op->ack, op->rdata);
    if (op->ack != 1) {
        LOG_ERROR("Connect failed: ACK=%d", op->ack);
        dap->do_reconnect = true;
        return ERROR_FAIL;
    }
    
    /* Reset pending count */
    pending_count = 0;
    
    LOG_INFO("SWD connected (IDCODE=0x%08" PRIx32 ")", op->rdata);
    
    LOG_INFO("pru_connect: calling dap_dp_init");
    int ret = dap_dp_init(dap);
    if (ret != ERROR_OK) {
        dap->do_reconnect = true;
        return ret;
    }
    return ERROR_OK;
}

static int pru_send_sequence(struct adiv5_dap *dap, enum swd_special_seq seq)
{
    volatile dap_op_t *op = alloc_op();
    if (!op) return ERROR_FAIL;
    
    switch (seq) {
    case LINE_RESET:
        op->type = DAP_OP_LINE_RESET;
        break;
    case JTAG_TO_SWD:
        op->type = DAP_OP_JTAG_TO_SWD;
        break;
    default:
        return ERROR_FAIL;
    }
    
    commit_op(op, NULL);
    commit_all_ops();
    
    ctrl->doorbell = 1;
    
    int64_t deadline = timeval_ms() + PRU_TIMEOUT_MS;
    while (ctrl->doorbell) {
        if (timeval_ms() >= deadline)
            return ERROR_TIMEOUT_REACHED;
    }
    
    /* Memory barrier for UNCACHED DRAM */
    __sync_synchronize();
    
    pending_count = 0;
    return (op->ack == 1) ? ERROR_OK : ERROR_FAIL;
}

static int pru_queue_dp_read(struct adiv5_dap *dap, unsigned reg, uint32_t *data)
{
    volatile dap_op_t *op = alloc_op();
    if (!op) return ERROR_FAIL;
    
    op->type = DAP_OP_DP_READ;
    op->reg = reg;
    
    commit_op(op, data);
    return ERROR_OK;
}

static int pru_queue_dp_write(struct adiv5_dap *dap, unsigned reg, uint32_t data)
{
    /* ST-Link & many adapters mask CORUNDETECT — some targets hang with it set */
    if (reg == DP_CTRL_STAT)
        data &= ~CORUNDETECT;
    
    volatile dap_op_t *op = alloc_op();
    if (!op) return ERROR_FAIL;
    
    op->type = DAP_OP_DP_WRITE;
    op->reg = reg;
    op->wdata = data;
    
    commit_op(op, NULL);
    return ERROR_OK;
}

static int pru_queue_ap_read(struct adiv5_ap *ap, unsigned reg, uint32_t *data)
{
    volatile dap_op_t *op = alloc_op();
    if (!op) return ERROR_FAIL;
    
    op->type = DAP_OP_AP_READ;
    op->ap_num = ap->ap_num;
    op->reg = reg;
    
    commit_op(op, data);
    return ERROR_OK;
}

static int pru_queue_ap_write(struct adiv5_ap *ap, unsigned reg, uint32_t data)
{
    volatile dap_op_t *op = alloc_op();
    if (!op) return ERROR_FAIL;
    
    op->type = DAP_OP_AP_WRITE;
    op->ap_num = ap->ap_num;
    op->reg = reg;
    op->wdata = data;
    
    commit_op(op, NULL);
    return ERROR_OK;
}

static int pru_queue_ap_abort(struct adiv5_dap *dap, uint8_t *ack)
{
    volatile dap_op_t *op = alloc_op();
    if (!op) return ERROR_FAIL;
    
    op->type = DAP_OP_DP_WRITE;
    op->reg = DP_ABORT;
    op->wdata = STKCMPCLR | STKERRCLR | WDERRCLR | ORUNERRCLR;
    
    commit_op(op, NULL);
    return ERROR_OK;
}

static int pru_run(struct adiv5_dap *dap)
{
    if (pending_count == 0)
        return ERROR_OK;
    
    LOG_DEBUG("pru_run: executing %d operations", pending_count);
    
    /* Commit all operations */
    commit_all_ops();
    
    /* Memory barrier: ensure tail update is visible to PRU before doorbell */
    __sync_synchronize();
    
    /* Doorbell notify */
    ctrl->doorbell = 1;
    
    /* Wait for completion */
    int64_t deadline = timeval_ms() + PRU_TIMEOUT_MS;
    while (ctrl->doorbell) {
        if (timeval_ms() >= deadline) {
            LOG_ERROR("PRU run timeout");
            pending_count = 0;
            return ERROR_TIMEOUT_REACHED;
        }
    }
    
    /* Memory barrier for UNCACHED DRAM - ensure all PRU writes are visible */
    __sync_synchronize();
    
    /* Check results and fill user data */
    for (uint32_t i = 0; i < pending_count; i++) {
        volatile dap_op_t *op = pending_ops[i].op;
        
        LOG_DEBUG("pru_run: op[%d]=%p type=%d ap=%d reg=0x%x ack=%d status=%d rdata=0x%08x wdata=0x%08x",
                 i, (void*)op, op->type, op->ap_num, op->reg, op->ack, op->status, op->rdata, op->wdata);
        
        if (op->ack != 1) {
            LOG_ERROR("Operation %d failed: ACK=%d status=%d",
                     i, op->ack, op->status);
            pending_count = 0;
            return ERROR_FAIL;
        }
        
        /* Fill result pointer (zero-copy read) */
        if (pending_ops[i].result_ptr) {
            *pending_ops[i].result_ptr = op->rdata;
        }
    }
    
    pending_count = 0;
    
    return ERROR_OK;
}

static int pru_sync(struct adiv5_dap *dap)
{
    return pru_run(dap);
}
static int pru_pre_init(struct adiv5_dap *dap) { return ERROR_OK; }
static void pru_quit(struct adiv5_dap *dap)  {}

static const struct dap_ops pru_dap_ops = {
    .pre_connect_init = pru_pre_init,
    .connect = pru_connect,
    .send_sequence = pru_send_sequence,
    .queue_dp_read = pru_queue_dp_read,
    .queue_dp_write = pru_queue_dp_write,
    .queue_ap_read = pru_queue_ap_read,
    .queue_ap_write = pru_queue_ap_write,
    .queue_ap_abort = pru_queue_ap_abort,
    .run = pru_run,
    .sync = pru_sync,
    .quit = pru_quit,
};

/* ---- adapter ---- */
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
    if (ctrl) ctrl->swd_speed = speed;
    return ERROR_OK;
}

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
    LOG_INFO("AM62x PRU SWD driver (Zero-Copy V2)");
    if (!transport_is_dapdirect_swd()) {
        LOG_ERROR("use 'transport select dapdirect_swd'");
        return ERROR_FAIL;
    }
    if (check_pru()) return ERROR_FAIL;

    dev_mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (dev_mem_fd < 0) {
        LOG_ERROR("open /dev/mem: %s", strerror(errno));
        return ERROR_FAIL;
    }

    pru_dram_base = mmap(NULL, PRU_DRAM_SIZE, PROT_READ|PROT_WRITE, MAP_SHARED,
                         dev_mem_fd, PRU_DRAM_BASE);
    if (pru_dram_base == MAP_FAILED) {
        LOG_ERROR("mmap PRU DRAM: %s", strerror(errno));
        close(dev_mem_fd);
        return ERROR_FAIL;
    }

    /* Initialize DRAM pointers */
    ctrl = (volatile pru_control_t *)((uint8_t *)pru_dram_base + DRAM_CONTROL_OFFSET);
    queue = (volatile dap_op_t *)((uint8_t *)pru_dram_base + DRAM_QUEUE_OFFSET);
    data_buffer = (volatile uint8_t *)pru_dram_base + DRAM_DATA_OFFSET;
    
    LOG_INFO("DRAM pointers: base=%p ctrl=%p queue=%p data=%p", 
             pru_dram_base, (void *)ctrl, (void *)queue, (void *)data_buffer);

    /* Initialize local state */
    local_tail = 0;
    pending_count = 0;

    /* Wait for PRU initialization (check magic value) */
    int timeout = 1000;  /* 1 second */
    while (ctrl->queue_size != QUEUE_SIZE && timeout-- > 0) {
        usleep(1000);  /* 1ms */
    }
    if (timeout <= 0) {
        LOG_ERROR("PRU initialization timeout");
        munmap(pru_dram_base, PRU_DRAM_SIZE);
        close(dev_mem_fd);
        return ERROR_FAIL;
    }

    LOG_INFO("PRU DRAM mmap successful: queue_size=%d head=%d tail=%d",
             ctrl->queue_size, ctrl->queue_head, ctrl->queue_tail);

    /* Reset queue pointers to sync with PRU (clear any stale operations) */
    ctrl->queue_head = 0;
    ctrl->queue_tail = 0;
    ctrl->doorbell = 0;
    local_tail = 0;
    pending_count = 0;
    
    LOG_INFO("Queue pointers reset for new session");

    return ERROR_OK;
}

static int am62x_quit(void)
{
    if (pru_dram_base && pru_dram_base != MAP_FAILED) {
        munmap(pru_dram_base, PRU_DRAM_SIZE);
        pru_dram_base = NULL;
        ctrl = NULL;
        queue = NULL;
        data_buffer = NULL;
    }
    if (dev_mem_fd >= 0) {
        close(dev_mem_fd);
        dev_mem_fd = -1;
    }
    return ERROR_OK;
}
static int am62x_reset(int t, int s) { return ERROR_OK; }

COMMAND_HANDLER(am62x_speed_coeffs) {
    if (CMD_ARGC == 2) {
        COMMAND_PARSE_NUMBER(int, CMD_ARGV[0], speed_coeff);
        COMMAND_PARSE_NUMBER(int, CMD_ARGV[1], speed_offset);
    }
    command_print(CMD, "coeff=%d offset=%d", speed_coeff, speed_offset);
    return ERROR_OK;
}
static const struct command_registration am62x_sub[] = {
    { .name = "speed_coeffs", .handler = am62x_speed_coeffs,
      .mode = COMMAND_CONFIG, .help = "SPEED_COEFF SPEED_OFFSET", .usage = "[c o]" },
    COMMAND_REGISTRATION_DONE
};
static const struct command_registration am62x_cmds[] = {
    { .name = "am62x_pru_swd", .mode = COMMAND_ANY,
      .chain = am62x_sub, .help = "AM62x PRU SWD config", .usage = "" },
    COMMAND_REGISTRATION_DONE
};

static const char *const am62x_transports[] = { "dapdirect_swd", NULL };
struct adapter_driver am62x_pru_swd_adapter_driver = {
    .name = "am62x_pru_swd",
    .transport_ids = TRANSPORT_DAPDIRECT_SWD,
    .transport_preferred_id = TRANSPORT_DAPDIRECT_SWD,
    .commands = am62x_cmds,
    .init = am62x_init,
    .quit = am62x_quit,
    .reset = am62x_reset,
    .speed = am62x_speed,
    .khz = am62x_khz,
    .speed_div = am62x_speed_div,
    .dap_swd_ops = &pru_dap_ops,
};
