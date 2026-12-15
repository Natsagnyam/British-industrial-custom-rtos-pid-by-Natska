#include <stdio.h>
#include <string.h>
#include "runtime_detector.h"

#define NATSKA_FAULT_MAGIC 0x4E415453U /* "NATS" */

#if defined(__GNUC__)
#define NATSKA_NOINIT __attribute__((section(".noinit")))
#else
#define NATSKA_NOINIT
#endif

typedef struct {
    uint32_t resource_id;
    uint32_t last_owner;
    uint32_t last_tick;
    uint8_t active_access;
} race_watch_entry_t;

#define RACE_WATCH_SLOTS 16U

static NATSKA_NOINIT natska_persistent_fault_t g_fault_state;

static natska_pool_slot_t g_pool[DETECTOR_POOL_SLOTS];
static race_watch_entry_t g_race_table[RACE_WATCH_SLOTS];
static natska_fault_event_t g_evt_ring[DETECTOR_EVENT_RING_SIZE];

static volatile uint32_t g_evt_head = 0U;
static volatile uint32_t g_evt_tail = 0U;
static uint32_t g_leak_max_age_ticks = 500U;


__attribute__((weak)) void usart2_write_bytes(const uint8_t *data, uint32_t len)
{
    (void)data;
    (void)len;
}

static void u32_to_hex(uint32_t val, char out[9])
{
    static const char hex[] = "0123456789ABCDEF";
    for (int i = 7; i >= 0; --i) {
        out[i] = hex[val & 0xFU];
        val >>= 4;
    }
    out[8] = '\0';
}

void usart2_send_fault_line(const natska_fault_event_t *evt)
{
    if (evt == NULL) {
        return;
    }
    char hex_tick[9];
    char hex_type[9];
    char hex_code[9];
    char hex_d0[9];
    char hex_d1[9];
    char line[128];

    u32_to_hex(evt->tick, hex_tick);
    u32_to_hex((uint32_t)evt->fault_type, hex_type);
    u32_to_hex((uint32_t)evt->code, hex_code);
    u32_to_hex(evt->detail0, hex_d0);
    u32_to_hex(evt->detail1, hex_d1);

    int n = snprintf(
        line,
        sizeof(line),
        "[DETECTOR] tick=0x%s type=0x%s code=0x%s d0=0x%s d1=0x%s\r\n",
        hex_tick,
        hex_type,
        hex_code,
        hex_d0,
        hex_d1);

    if (n > 0) {
        uint32_t len = (n < (int)sizeof(line)) ? (uint32_t)n : (uint32_t)(sizeof(line) - 1U);
        usart2_write_bytes((const uint8_t *)line, len);
    }
}

static void push_event(uint32_t tick, uint16_t type, uint16_t code, uint32_t d0, uint32_t d1)
{
    uint32_t next_head = (g_evt_head + 1U) & DETECTOR_EVENT_RING_MASK;
    if (next_head == g_evt_tail) {
        /* Drop oldest event to keep ring non-blocking */
        g_evt_tail = (g_evt_tail + 1U) & DETECTOR_EVENT_RING_MASK;
    }
    g_evt_ring[g_evt_head].tick = tick;
    g_evt_ring[g_evt_head].fault_type = type;
    g_evt_ring[g_evt_head].code = code;
    g_evt_ring[g_evt_head].detail0 = d0;
    g_evt_ring[g_evt_head].detail1 = d1;
    g_evt_head = next_head;
}

static race_watch_entry_t *find_or_alloc_race_slot(uint32_t resource_id)
{
    uint32_t free_idx = RACE_WATCH_SLOTS;
    for (uint32_t i = 0U; i < RACE_WATCH_SLOTS; ++i) {
        if (g_race_table[i].resource_id == resource_id) {
            return &g_race_table[i];
        }
        if (free_idx == RACE_WATCH_SLOTS && g_race_table[i].resource_id == 0U) {
            free_idx = i;
        }
    }
    if (free_idx < RACE_WATCH_SLOTS) {
        g_race_table[free_idx].resource_id = resource_id;
        return &g_race_table[free_idx];
    }
    return &g_race_table[0U];
}

void natska_detector_init(uint32_t leak_max_age_ticks)
{
    if (leak_max_age_ticks > 0U) {
        g_leak_max_age_ticks = leak_max_age_ticks;
    }
    if (g_fault_state.magic != NATSKA_FAULT_MAGIC) {
        memset(&g_fault_state, 0, sizeof(g_fault_state));
        g_fault_state.magic = NATSKA_FAULT_MAGIC;
    }
    memset(g_pool, 0, sizeof(g_pool));
    memset(g_race_table, 0, sizeof(g_race_table));
    g_evt_head = 0U;
    g_evt_tail = 0U;
}

void natska_detector_check_race(uint32_t resource_id, uint32_t owner_id, bool lock_held, uint32_t now_tick)
{
    race_watch_entry_t *entry = find_or_alloc_race_slot(resource_id);
    bool race_detected = false;

    if (!lock_held) {
        if (entry->active_access != 0U && entry->last_owner != owner_id) {
            race_detected = true;
        } else if (entry->last_owner != 0U && entry->last_owner != owner_id &&
                   (now_tick - entry->last_tick) <= 1U) {
            race_detected = true;
        }
    }

    entry->active_access = lock_held ? (uint8_t)0U : (uint8_t)1U;
    entry->last_owner = owner_id;
    entry->last_tick = now_tick;

    if (race_detected) {
        g_fault_state.active_flags |= FAULT_RACE_CONDITION;
        g_fault_state.race_count += 1U;
        push_event(now_tick, FAULT_RACE_CONDITION, 0xE001U, resource_id, owner_id);
    }
}

int32_t natska_detector_pool_alloc(uint16_t size_bytes, uint32_t tag, uint32_t now_tick)
{
    for (uint32_t i = 0U; i < DETECTOR_POOL_SLOTS; ++i) {
        if (!g_pool[i].in_use) {
            g_pool[i].in_use = 1U;
            g_pool[i].reported_leak = 0U;
            g_pool[i].alloc_tick = now_tick;
            g_pool[i].tag = tag;
            g_pool[i].size_bytes = size_bytes;
            return (int32_t)i;
        }
    }
    g_fault_state.active_flags |= FAULT_MEMORY_LEAK;
    g_fault_state.leak_count += 1U;
    push_event(now_tick, FAULT_MEMORY_LEAK, 0x1E02U, tag, size_bytes);
    return -1;
}

void natska_detector_pool_free(int32_t slot_id)
{
    if (slot_id >= 0 && (uint32_t)slot_id < DETECTOR_POOL_SLOTS) {
        g_pool[(uint32_t)slot_id].in_use = 0U;
        g_pool[(uint32_t)slot_id].reported_leak = 0U;
    }
}

uint32_t natska_detector_pool_active_count(void)
{
    uint32_t count = 0U;
    for (uint32_t i = 0U; i < DETECTOR_POOL_SLOTS; ++i) {
        if (g_pool[i].in_use) {
            count += 1U;
        }
    }
    return count;
}

void natska_detector_tick(uint32_t now_tick)
{
    for (uint32_t i = 0U; i < DETECTOR_POOL_SLOTS; ++i) {
        if (g_pool[i].in_use && !g_pool[i].reported_leak) {
            uint32_t age = now_tick - g_pool[i].alloc_tick;
            if (age >= g_leak_max_age_ticks) {
                g_pool[i].reported_leak = 1U;
                g_fault_state.active_flags |= FAULT_MEMORY_LEAK;
                g_fault_state.leak_count += 1U;
                push_event(now_tick, FAULT_MEMORY_LEAK, 0x1E01U, g_pool[i].tag, age);
            }
        }
    }
}

void natska_detector_kernel_panic(uint32_t code, const char *msg, uint32_t line, uint32_t now_tick)
{
    g_fault_state.magic = NATSKA_FAULT_MAGIC;
    g_fault_state.active_flags |= FAULT_KERNEL_PANIC;
    g_fault_state.panic_count += 1U;
    g_fault_state.panic_code = code;
    g_fault_state.panic_line = line;
    g_fault_state.panic_tick = now_tick;

    memset(g_fault_state.panic_msg, 0, sizeof(g_fault_state.panic_msg));
    if (msg != NULL) {
        strncpy(g_fault_state.panic_msg, msg, sizeof(g_fault_state.panic_msg) - 1U);
    }

    push_event(now_tick, FAULT_KERNEL_PANIC, (uint16_t)(code & 0xFFFFU), line, code);
}

void natska_detector_record_hard_fault(
    const uint32_t *stacked_sp,
    uint32_t cfsr,
    uint32_t hfsr,
    uint32_t bfar,
    uint32_t mmfar)
{
    g_fault_state.magic = NATSKA_FAULT_MAGIC;
    g_fault_state.active_flags |= FAULT_HARD_FAULT;
    g_fault_state.hard_fault_count += 1U;

    if (stacked_sp != NULL) {
        g_fault_state.hf_r0 = stacked_sp[0];
        g_fault_state.hf_r1 = stacked_sp[1];
        g_fault_state.hf_r2 = stacked_sp[2];
        g_fault_state.hf_r3 = stacked_sp[3];
        g_fault_state.hf_r12 = stacked_sp[4];
        g_fault_state.hf_lr = stacked_sp[5];
        g_fault_state.hf_pc = stacked_sp[6];
        g_fault_state.hf_xpsr = stacked_sp[7];
    }
    g_fault_state.scb_cfsr = cfsr;
    g_fault_state.scb_hfsr = hfsr;
    g_fault_state.scb_bfar = bfar;
    g_fault_state.scb_mmfar = mmfar;

    push_event(g_fault_state.panic_tick, FAULT_HARD_FAULT, (uint16_t)(cfsr & 0xFFFFU), g_fault_state.hf_pc, cfsr);
}

bool natska_detector_pop_event(natska_fault_event_t *out_evt)
{
    if (out_evt == NULL || g_evt_tail == g_evt_head) {
        return false;
    }
    *out_evt = g_evt_ring[g_evt_tail];
    g_evt_tail = (g_evt_tail + 1U) & DETECTOR_EVENT_RING_MASK;
    return true;
}

const natska_persistent_fault_t *natska_detector_get_persistent(void)
{
    return &g_fault_state;
}

void natska_detector_clear_faults(void)
{
    g_fault_state.active_flags = FAULT_NONE;
}

#if defined(__arm__) || defined(__thumb__)
void hard_fault_c_handler(uint32_t *sp)
{
    volatile const uint32_t *p_cfsr = (volatile const uint32_t *)0xE000ED28U;
    volatile const uint32_t *p_hfsr = (volatile const uint32_t *)0xE000ED2CU;
    volatile const uint32_t *p_mmfar = (volatile const uint32_t *)0xE000ED34U;
    volatile const uint32_t *p_bfar = (volatile const uint32_t *)0xE000ED38U;

    natska_detector_record_hard_fault(sp, *p_cfsr, *p_hfsr, *p_bfar, *p_mmfar);

    while (1) {
        __asm__ volatile("nop");
    }
}

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm__ volatile(
        "tst lr, #4          \n"
        "ite eq              \n"
        "mrseq r0, msp       \n"
        "mrsne r0, psp       \n"
        "b hard_fault_c_handler\n");
}
#endif