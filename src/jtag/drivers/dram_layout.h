/*
 * PRU SWD Zero-Copy DRAM Layout
 * 
 * Physical DRAM: 0x30040000 - 0x30041FFF (8KB)
 * 
 * Layout:
 *   0x0000 - 0x0FFF (4KB): PRU workspace (stack, locals)
 *   0x1000 - 0x103F (64B): Control block (pru_control_t)
 *   0x1040 - 0x17FF (1.75KB): Ring queue (64 × dap_op_t)
 *   0x1800 - 0x1FFF (2KB): Data buffer (for MEM_READ/WRITE)
 */

#ifndef DRAM_LAYOUT_H
#define DRAM_LAYOUT_H

#include <stdint.h>

/* DRAM memory offsets */
#define DRAM_CONTROL_OFFSET  0x1000
#define DRAM_QUEUE_OFFSET    0x1040
#define DRAM_DATA_OFFSET     0x1800

/* Queue configuration */
#define QUEUE_SIZE           64
#define DATA_BUFFER_SIZE     2048

/* DAP operation types */
typedef enum {
    DAP_OP_NONE = 0,
    DAP_OP_DP_READ,
    DAP_OP_DP_WRITE,
    DAP_OP_AP_READ,
    DAP_OP_AP_WRITE,
    DAP_OP_MEM_READ,
    DAP_OP_MEM_WRITE,
    DAP_OP_CONNECT,
    DAP_OP_DISCONNECT,
    DAP_OP_LINE_RESET,
    DAP_OP_JTAG_TO_SWD,
} dap_op_type_t;

/* DAP operation structure (48 bytes) */
typedef struct {
    uint32_t type      : 8;
    uint32_t flags     : 8;
    uint32_t ap_num    : 8;
    uint32_t reserved1 : 8;
    
    uint32_t reg;
    
    uint32_t wdata;
    uint32_t rdata;
    
    uint32_t ack       : 3;
    uint32_t status    : 5;
    uint32_t reserved2 : 24;
    
    uint32_t addr_hi;
    uint32_t count;
    uint32_t csw_value;
    uint32_t data_offset;
    uint32_t reserved3;
    uint32_t reserved4;
    uint32_t _pad;
} dap_op_t;

/* Control block structure (64 bytes) */
typedef struct {
    volatile uint32_t doorbell;
    volatile uint32_t status;
    volatile uint32_t queue_head;
    volatile uint32_t queue_tail;
    
    uint32_t queue_size;
    uint32_t total_ops;
    
    uint32_t error_count;
    
    uint32_t select_cache;
    uint32_t select_valid : 1;
    uint32_t connected    : 1;
    uint32_t reserved_flags : 30;
    
    uint32_t swd_speed;
    
    uint32_t reserved[6];
} pru_control_t;

#endif /* DRAM_LAYOUT_H */
