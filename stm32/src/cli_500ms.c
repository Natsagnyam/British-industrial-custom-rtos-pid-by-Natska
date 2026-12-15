#include "cli_500ms.h"
#include "runtime_detector.h"
#include "MultiTasking_BLDC.h"

#include <stddef.h>

extern void usart2_write_bytes(const uint8_t *data, uint32_t len);

static uint32_t g_last_cli_ms = 0U;
static uint32_t g_cli_now_ms = 0U;
static char g_cli_line[96];

static uint32_t append_str(char *buf, uint32_t cap, uint32_t idx, const char *s)
{
    while (*s != '\0' && (idx + 1U) < cap) {
        buf[idx] = *s;
        idx += 1U;
        s += 1;
    }
    return idx;
}

static uint32_t append_u32_dec(char *buf, uint32_t cap, uint32_t idx, uint32_t val)
{
    char tmp[10];
    uint32_t n = 0U;

    if (val == 0U) {
        tmp[0] = '0';
        n = 1U;
    } else {
        while (val > 0U && n < sizeof(tmp)) {
            tmp[n] = (char)('0' + (val % 10U));
            val /= 10U;
            n += 1U;
        }
    }

    while (n > 0U && (idx + 1U) < cap) {
        n -= 1U;
        buf[idx] = tmp[n];
        idx += 1U;
    }
    return idx;
}

static uint32_t append_u32_hex8(char *buf, uint32_t cap, uint32_t idx, uint32_t val)
{
    static const char hex[] = "0123456789ABCDEF";
    for (int shift = 28; shift >= 0 && (idx + 1U) < cap; shift -= 4) {
        buf[idx] = hex[(val >> (uint32_t)shift) & 0xFU];
        idx += 1U;
    }
    return idx;
}

void init_cli_500ms_poll(uint32_t start_ms)
{
    g_last_cli_ms = start_ms;
    g_cli_now_ms = start_ms;
    static const char boot_msg[] = "CLI INIT\r\n";
    usart2_write_bytes((const uint8_t *)boot_msg, (uint32_t)(sizeof(boot_msg) - 1U));
}

void cli_500ms_poll(uint32_t now_ms, uint32_t rpm_x10, uint32_t fault_flags)
{
    g_cli_now_ms = now_ms;
    if ((now_ms - g_last_cli_ms) < 500U) {
        return;
    }
    g_last_cli_ms = now_ms;

    uint32_t idx = 0U;
    idx = append_str(g_cli_line, sizeof(g_cli_line), idx, "CLI t=");
    idx = append_u32_dec(g_cli_line, sizeof(g_cli_line), idx, now_ms);
    idx = append_str(g_cli_line, sizeof(g_cli_line), idx, "ms rpm01=");
    idx = append_u32_dec(g_cli_line, sizeof(g_cli_line), idx, rpm_x10);
    idx = append_str(g_cli_line, sizeof(g_cli_line), idx, " flg=0x");
    idx = append_u32_hex8(g_cli_line, sizeof(g_cli_line), idx, fault_flags);
    idx = append_str(g_cli_line, sizeof(g_cli_line), idx, "\r\n");
    g_cli_line[idx] = '\0';

    usart2_write_bytes((const uint8_t *)g_cli_line, idx);

    natska_fault_event_t evt;
    while (natska_detector_pop_event(&evt)) {
        usart2_send_fault_line(&evt);
    }
}

void cli_500ms_task_init(void)
{
    init_cli_500ms_poll(0U);
}

void cli_500ms_task_run(void)
{
    g_cli_now_ms += POLLING_SPEED_TASK_CLI_500_ms;
    cli_500ms_poll(g_cli_now_ms, 0U, 0U);
}
