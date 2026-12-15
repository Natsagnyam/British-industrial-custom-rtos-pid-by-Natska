#ifndef CLI_500MS_H
#define CLI_500MS_H

#include <stdint.h>
#include "runtime_detector.h"

#ifdef __cplusplus
extern "C" {
#endif

void init_cli_500ms_poll(uint32_t start_ms);
void cli_500ms_poll(uint32_t now_ms, uint32_t rpm_x10, uint32_t fault_flags);

/* TaskFunc_t (void (*)(void)) adapters for MultiTask_Init */
void cli_500ms_task_init(void);
void cli_500ms_task_run(void);

#ifdef __cplusplus
}
#endif

#endif
