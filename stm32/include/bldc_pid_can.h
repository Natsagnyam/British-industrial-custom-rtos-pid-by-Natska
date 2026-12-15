#ifndef BLDC_PID_CAN_H_
#define BLDC_PID_CAN_H_

#include <stdint.h>
#include <stdbool.h>

/* USB Framing State Machine States */
typedef enum {
    NATSKA_RX_SOF1 = 0,
    NATSKA_RX_SOF2,
    NATSKA_RX_CMD,
    NATSKA_RX_LEN,
    NATSKA_RX_PAYLOAD,
    NATSKA_RX_CRC_LO,
    NATSKA_RX_CRC_HI
} NatskaUsbState_t;

/* Modbus RTU State Machine States */
typedef enum {
    MODBUS_STATE_IDLE = 0,
    MODBUS_STATE_RX_DATA,
    MODBUS_STATE_PROCESS
} ModbusState_t;

/* Industrial Modbus Register Mapping (0-based holding registers) */
typedef enum {
    MB_REG_EGUI_POT = 0,      /* RW: eGUI Potentiometer Target (0..1000) */
    MB_REG_T1_LAG,            /* RW: T1 Lag Time Constant (ticks) */
    MB_REG_T2_LEAD,           /* RW: T2 Lead Time Constant (ticks) */
    MB_REG_T3_INT,            /* RW: T3 Integrator Time Constant (ticks) */
    MB_REG_T4_DIFF,           /* RW: T4 Differentiator Time Constant (ticks) */
    MB_REG_K1_LAG,            /* RW: K1 Lag Gain */
    MB_REG_K2_LEAD,           /* RW: K2 Lead Gain */
    MB_REG_K3_INT,            /* RW: K3 Integrator Gain */
    MB_REG_K4_DIFF,           /* RW: K4 Differentiator Gain */
    MB_REG_K5_OUT,            /* RW: K5 System Gain */
    MB_REG_TM_PLANT,          /* RW: Tm Plant Time Constant */
    MB_REG_KM_PLANT,          /* RW: Km Plant Gain */
    MB_REG_ENABLE_ID,         /* RW: 0 = Bypassed/Shunted, 1 = I+D Enabled */
    MB_REG_FEEDBACK_MODE,     /* RW: 1 = Real HW, 2 = Simulated Feedback */
    MB_REG_PWM_DUTY,          /* RO: Current PWM Duty Cycle (0..1000) */
    MB_REG_ADC_PWM,           /* RO: ADC Pot/PWM value */
    MB_REG_MAIN_OUTPUT,       /* RO: PID Loop Main Output */
    MB_REG_COMM_STEP,         /* RO: Current Commutation Step (0..5) */
    MB_REG_GATE_MASK,         /* RO: Active Gate Mask */
    MB_REG_ERROR_POS,         /* RO: Current Positive Error */
    MB_REG_COUNT
} ModbusReg_t;

typedef struct {
    int32_t  egui_pot;
    int32_t  adc_stm32_pwm;
    int64_t  t1_lag;
    int64_t  t2_lead;
    int64_t  t3_int;
    int64_t  t4_diff;
    int64_t  k1_lag;
    int64_t  k2_lead;
    int64_t  k3_int;
    int64_t  k4_diff;
    int64_t  k5_out;
    int64_t  tm_plant;
    int64_t  km_plant;
    int64_t  int_limit;
    uint8_t  enable_id;      /* 0 = Shunt I & D (default), 1 = Active I & D */
    uint8_t  feedback_mode;  /* 1 = Real HW Feedback, 2 = Simulated Feedback */
} MotorTuning_t;

typedef struct {
    int64_t  step_in;
    int64_t  feedback;
    int64_t  error_pos;
    int64_t  lag_out;
    int64_t  lead_out;
    int64_t  int_out;
    int64_t  diff_out;
    int64_t  main_output;
    int64_t  sim_plant_out;
    uint8_t  comm_step;      /* 0..5 (120-deg electrical steps) */
    uint8_t  gate_mask_6ch;  /* Bits 0..2: IN1..IN3, Bits 3..5: EN1..EN3 */
    uint16_t pwm_duty;
} MotorTelemetry_t;

extern MotorTuning_t g_tuning;
extern MotorTelemetry_t g_telem;
extern uint16_t g_modbus_regs[MB_REG_COUNT];

uint16_t crc16_lookup(const uint8_t *data, uint16_t len);
void usb_rx_state_machine_byte(uint8_t byte);
void modbus_rx_byte(uint8_t byte);
void run_modbus_task(void);

void init_comm_ctrl(void);
void run_comm_ctrl(void);
void init_adc_feedback(void);
void run_adc_feedback(void);
void init_pid_loop(void);
void run_pid_loop(void);
void init_can_bus(void);
void run_can_bus(void);
void init_usb_telem(void);
void run_usb_telem(void);
void init_diag_health(void);
void run_diag_health(void);

#endif /* BLDC_PID_CAN_H_ */
