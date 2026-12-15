#ifndef NATSKA_RUNTIME_DETECTOR_H
#define NATSKA_RUNTIME_DETECTOR_H

#include <stdint.h>
#include <stdbool.h>


#ifdef __cplusplus
extern "C" {
#endif

#define DETECTOR_POOL_SLOTS       32U
#define DETECTOR_EVENT_RING_SIZE  64U /* Power of 2: mask = 63U */
#define DETECTOR_EVENT_RING_MASK  (DETECTOR_EVENT_RING_SIZE - 1U)

typedef enum {
    FAULT_NONE = 0U,
    FAULT_RACE_CONDITION = 1U << 0,
    FAULT_MEMORY_LEAK = 1U << 1,
    FAULT_HARD_FAULT = 1U << 2,
    FAULT_KERNEL_PANIC = 1U << 3,
} natska_fault_flags_t;

typedef struct {
    uint32_t tick;
    uint16_t fault_type;
    uint16_t code;
    uint32_t detail0;
    uint32_t detail1;
} natska_fault_event_t;

typedef struct {
    uint32_t magic;
    uint32_t active_flags;
    uint32_t race_count;
    uint32_t leak_count;
    uint32_t hard_fault_count;
    uint32_t panic_count;

    /* Stacked Cortex-M4 & SCB fault registers */
    uint32_t hf_r0;
    uint32_t hf_r1;
    uint32_t hf_r2;
    uint32_t hf_r3;
    uint32_t hf_r12;
    uint32_t hf_lr;
    uint32_t hf_pc;
    uint32_t hf_xpsr;
    uint32_t scb_cfsr;
    uint32_t scb_hfsr;
    uint32_t scb_bfar;
    uint32_t scb_mmfar;

    /* Kernel / RTOS panic details */
    uint32_t panic_code;
    uint32_t panic_line;
    uint32_t panic_tick;
    char panic_msg[48];
} natska_persistent_fault_t;

typedef struct {
    uint32_t alloc_tick;
    uint32_t tag;
    uint8_t in_use;
    uint8_t reported_leak;
    uint16_t size_bytes;
} natska_pool_slot_t;

void natska_detector_init(uint32_t leak_max_age_ticks);
void natska_detector_tick(uint32_t now_tick);

/* Race condition detector: call on shared-resource access with owner_id (e.g. 1=ISR, 2=Task)
 * and lock_held=true if protected by critical section / atomic guard. */
void natska_detector_check_race(uint32_t resource_id, uint32_t owner_id, bool lock_held, uint32_t now_tick);

/* Static pool leak detector (no malloc/free): tracks block lifetime and flags overdue blocks. */
int32_t natska_detector_pool_alloc(uint16_t size_bytes, uint32_t tag, uint32_t now_tick);
void natska_detector_pool_free(int32_t slot_id);
uint32_t natska_detector_pool_active_count(void);

/* Kernel / RTOS panic and hard fault entry points */
void natska_detector_kernel_panic(uint32_t code, const char *msg, uint32_t line, uint32_t now_tick);
void natska_detector_record_hard_fault(const uint32_t *stacked_sp, uint32_t cfsr, uint32_t hfsr, uint32_t bfar, uint32_t mmfar);

/* Ring-buffer consumer for telemetry */
bool natska_detector_pop_event(natska_fault_event_t *out_evt);
const natska_persistent_fault_t *natska_detector_get_persistent(void);
void natska_detector_clear_faults(void);
void usart2_send_fault_line(const natska_fault_event_t *evt);

#ifdef __cplusplus
}
#endif

#endif /* NATSKA_RUNTIME_DETECTOR_H */