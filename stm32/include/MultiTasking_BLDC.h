#ifndef MULTITASKING_BLDC_H_
#define MULTITASKING_BLDC_H_

#include <stdint.h>
#include <stdbool.h>

/* Commutation option macro: 1 = Hall Sensor, 2 = Sensorless BEMF */
#define MOTOR_COMM_HALL       1
#define MOTOR_COMM_SENSORLESS 2

#ifndef MOTOR_COMM_MODE
#define MOTOR_COMM_MODE       MOTOR_COMM_HALL
#endif

/* Shunt / Bypass option for Integrator (T3) & Differentiator (T4): 0 = shunted/disabled */
#ifndef ENABLE_INT_DIFF_TERMS
#define ENABLE_INT_DIFF_TERMS 0
#endif

/* Natska_option: separates tasks in time (ms gap) so ISR runs freely without multi-task pileup */
#ifndef PHASE_SHIFT_MULTITASK
#define PHASE_SHIFT_MULTITASK 2U
#endif

typedef enum {
    ID_TASK_COMM_CTRL = 0,
    ID_TASK_PID_LOOP,
    ID_TASK_ADC_FEEDBACK,
    ID_TASK_CAN_BUS,
    ID_TASK_USB_TELEM,
    ID_TASK_DIAG_HEALTH,
    ID_TASK_CLI_500MS,
    MAX_NUM_TASK
} TaskId_t;

#define POLLING_SPEED_COMM_CTRL_ms     1U
#define POLLING_SPEED_PID_LOOP_ms      5U
#define POLLING_SPEED_ADC_FEEDBACK_ms  5U
#define POLLING_SPEED_CAN_BUS_ms       10U
#define POLLING_SPEED_USB_TELEM_ms     20U
#define POLLING_SPEED_DIAG_HEALTH_ms   100U
#define POLLING_SPEED_TASK_CLI_500_ms  500U


typedef void (*TaskFunc_t)(void);

typedef struct TaskCtrlBlock {
    uint32_t   tick_ctr;
    uint32_t   tick_period;
    int32_t    phase_shift;
    uint32_t   event_mask;
    uint32_t   status;
    TaskFunc_t init_cb;
    TaskFunc_t run_cb;
    void (*step_ctr)(struct TaskCtrlBlock *self);
} TaskCtrlBlock_t;

/* STM32F302 Timer & ADC1 DMA hardware hooks */
void STM32F302_Timers_ADC_Init(void);
void STM32F302_TIM1_ApplyGateAndPwm(uint8_t gate_mask_6ch, uint16_t pwm_duty);
int32_t STM32F302_ADC1_ReadPotRaw(void);
int32_t STM32F302_ADC1_ReadCurrentSense(void);

void MultiTask_Init(void);
void MultiTask_Tick1ms_ISR(void);

#endif /* MULTITASKING_BLDC_H_ */
