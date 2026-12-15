/* stm32/src/MultiTasking_BLDC.c */
#include "MultiTasking_BLDC.h"

#include "bldc_pid_can.h"
#include "cli_500ms.h"

#include <stddef.h>

static TaskCtrlBlock_t s_tasks[MAX_NUM_TASK];

static void task_step_ctr(TaskCtrlBlock_t *self) {
    if (self->phase_shift > 0) {
        self->phase_shift--;
        return;
    }
    if (self->tick_ctr == 0U) {
        self->tick_ctr = self->tick_period;
        if (self->run_cb != NULL) {
            self->run_cb();
        }
    } else {
        self->tick_ctr--;
    }
}

static bool register_task(TaskId_t id, TaskFunc_t init_cb, TaskFunc_t run_cb, uint32_t period_ms) {
    if (id >= MAX_NUM_TASK) {
        return false;
    }
    s_tasks[id].tick_period = (period_ms == 0U) ? 1U : period_ms;
    s_tasks[id].tick_ctr    = s_tasks[id].tick_period;
    s_tasks[id].phase_shift = (int32_t)((uint32_t)id * PHASE_SHIFT_MULTITASK);
    s_tasks[id].event_mask  = 0U;
    s_tasks[id].status      = 0U;
    s_tasks[id].init_cb     = init_cb;
    s_tasks[id].run_cb      = run_cb;
    s_tasks[id].step_ctr    = task_step_ctr;
    return true;
}

void MultiTask_Init(void) {
    register_task(ID_TASK_COMM_CTRL,    init_comm_ctrl,    run_comm_ctrl,    POLLING_SPEED_COMM_CTRL_ms);
    register_task(ID_TASK_PID_LOOP,     init_pid_loop,     run_pid_loop,     POLLING_SPEED_PID_LOOP_ms);
    register_task(ID_TASK_ADC_FEEDBACK, init_adc_feedback, run_adc_feedback, POLLING_SPEED_ADC_FEEDBACK_ms);
    register_task(ID_TASK_CAN_BUS,      init_can_bus,      run_can_bus,      POLLING_SPEED_CAN_BUS_ms);
    register_task(ID_TASK_USB_TELEM,    init_usb_telem,    run_usb_telem,    POLLING_SPEED_USB_TELEM_ms);
    register_task(ID_TASK_DIAG_HEALTH,  init_diag_health,  run_diag_health,  POLLING_SPEED_DIAG_HEALTH_ms);
    register_task(ID_TASK_CLI_500MS,    cli_500ms_task_init,  cli_500ms_task_run,  POLLING_SPEED_TASK_CLI_500_ms);
    
    for (uint32_t i = 0U; i < MAX_NUM_TASK; ++i) {
        if (s_tasks[i].init_cb != NULL) {
            s_tasks[i].init_cb();
        }
    }
}

void MultiTask_Tick1ms_ISR(void) {
    for (uint32_t i = 0U; i < MAX_NUM_TASK; ++i) {
        if (s_tasks[i].step_ctr != NULL) {
            s_tasks[i].step_ctr(&s_tasks[i]);
        }
    }
}