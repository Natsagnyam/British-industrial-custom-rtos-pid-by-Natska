// ### `stm32/src/bldc_pid_can.c`

#include "MultiTasking_BLDC.h"
#include "bldc_pid_can.h"
#include "stm32f302_hw.h"
#include "stm32f302x8.h"
#include <stddef.h>

#define CAN_ID_SETPOINT_RX 0x210U
#define CAN_ID_TELEM_A_TX   0x201U
#define CAN_ID_TELEM_B_TX   0x202U

#define MODBUS_SLAVE_ADDR  0x01U
#define USB_CMD_TELEM_TX   0x01U
#define USB_CMD_TUNING_RX  0x10U
#define USB_TELEM_LEN      29U

MotorTuning_t g_tuning = {
    .egui_pot      = 400,
    .adc_stm32_pwm = 0,
    .t1_lag        = 8,
    .t2_lead       = 16,
    .t3_int        = 50,
    .t4_diff       = 4,
    .k1_lag        = 1,
    .k2_lead       = 1,
    .k3_int        = 1,
    .k4_diff       = 1,
    .k5_out        = 1,
    .tm_plant      = 12,
    .km_plant      = 1,
    .int_limit     = 50000,
    .enable_id     = ENABLE_INT_DIFF_TERMS,
    .feedback_mode = 2U
};

MotorTelemetry_t g_telem = {0};

/* Modbus Holding Registers Bank */
uint16_t g_modbus_regs[MB_REG_COUNT] = {0U};

/* CRC-16/CCITT-FALSE Lookup Table (Poly 0x1021) */
static const uint16_t s_crc16_table[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
};

uint16_t crc16_lookup(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < len; ++i) {
        uint8_t idx = (uint8_t)((crc >> 8) ^ data[i]);
        crc = (uint16_t)((crc << 8) ^ s_crc16_table[idx]);
    }
    return crc;
}

/* Modbus RTU Standard CRC-16 (ANSI CRC-16: poly 0xA001) */
static uint16_t modbus_crc16(const uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < len; ++i) {
        crc ^= buf[i];
        for (uint8_t b = 0U; b < 8U; ++b) {
            if ((crc & 1U) != 0U) {
                crc = (crc >> 1U) ^ 0xA001U;
            } else {
                crc >>= 1U;
            }
        }
    }
    return crc;
}

static int64_t clamp_i64(int64_t val, int64_t lo, int64_t hi) {
    if (val > hi) return hi;
    if (val < lo) return lo;
    return val;
}

static int16_t sat_i16(int64_t val) {
    if (val > 32767) return 32767;
    if (val < -32768) return -32768;
    return (int16_t)val;
}

static int32_t sat_i32(int64_t val) {
    if (val > 2147483647LL) return 2147483647;
    if (val < -2147483648LL) return -2147483647 - 1;
    return (int32_t)val;
}

static uint8_t next_step_6(uint8_t step) {
    step++;
    return (step >= 6U) ? 0U : step;
}

static int32_t read_le_i32(const uint8_t *p) {
    uint32_t u = ((uint32_t)p[0])        |
                 ((uint32_t)p[1] << 8)  |
                 ((uint32_t)p[2] << 16) |
                 ((uint32_t)p[3] << 24);
    return (int32_t)u;
}

static void write_le_i32(uint8_t *dst, int32_t val) {
    uint32_t u = (uint32_t)val;
    dst[0] = (uint8_t)(u & 0xFFU);
    dst[1] = (uint8_t)((u >> 8) & 0xFFU);
    dst[2] = (uint8_t)((u >> 16) & 0xFFU);
    dst[3] = (uint8_t)((u >> 24) & 0xFFU);
}

static void lag(int64_t in1, int64_t T, int64_t *state, int64_t *out) {
    if (T < 2) T = 2;
    *state = *state + (in1 - *state) / T;
    *out = *state;
}

static void lead(int64_t in1, int64_t T2, int64_t *lag_state, int64_t *out) {
    int64_t out2 = 0;
    lag(in1, T2, lag_state, &out2);
    *out = in1 - out2;
}

static void integrator(int64_t in1, int64_t T3, int64_t Limit, int64_t *state, int64_t *out) {
    if (T3 < 2) T3 = 2;
    *state = clamp_i64(*state + (in1 / T3), -Limit, Limit);
    *out = *state;
}

static void differentiator(int64_t in1, int64_t T4, int64_t *prev_in, int64_t *out) {
    if (T4 < 2) T4 = 2;
    *out = (in1 - *prev_in) / T4;
    *prev_in = in1;
}

/* L6230 120° 6-Step Commutation Table:
 * Bits 0..2: IN1, IN2, IN3 (High-Side PWM Drive)
 * Bits 3..5: EN1, EN2, EN3 (Bridge enable; 2 active phases, 3rd floating)
 */
static const uint8_t s_comm_table[6] = {
    (1U << 0) | (1U << 3) | (1U << 4), /* Step 0: UH + VL */
    (1U << 0) | (1U << 3) | (1U << 5), /* Step 1: UH + WL */
    (1U << 1) | (1U << 4) | (1U << 5), /* Step 2: VH + WL */
    (1U << 1) | (1U << 3) | (1U << 4), /* Step 3: VH + UL */
    (1U << 2) | (1U << 3) | (1U << 5), /* Step 4: WH + UL */
    (1U << 2) | (1U << 4) | (1U << 5)  /* Step 5: WH + VL */
};

static const uint8_t s_hall_to_step[8] = { 0U, 0U, 2U, 1U, 4U, 5U, 3U, 0U };

void init_comm_ctrl(void) {
    STM32F302_Timers_ADC_Init();
    g_telem.comm_step = 0U;
}

void run_comm_ctrl(void) {
#if (MOTOR_COMM_MODE == MOTOR_COMM_HALL)
    uint8_t hall = STM32F302_ReadHallState();
    if (hall >= 1U && hall <= 6U) {
        g_telem.comm_step = s_hall_to_step[hall];
    } else if (g_tuning.feedback_mode == 2U) {
        g_telem.comm_step = next_step_6(g_telem.comm_step);
    }
#elif (MOTOR_COMM_MODE == MOTOR_COMM_SENSORLESS)
    g_telem.comm_step = next_step_6(g_telem.comm_step);
#endif

    uint8_t sector = s_comm_table[g_telem.comm_step];
    uint8_t pwm_gate = (g_telem.pwm_duty > 0U) ? 0x07U : 0x00U;
    g_telem.gate_mask_6ch = (uint8_t)((sector & 0x38U) | ((sector & 0x07U) & pwm_gate));
    STM32F302_TIM1_ApplyGateAndPwm(g_telem.gate_mask_6ch, g_telem.pwm_duty);
}

void init_adc_feedback(void) {
    g_telem.feedback = 0;
}

void run_adc_feedback(void) {
    g_tuning.adc_stm32_pwm = STM32F302_ADC1_ReadPotRaw();
    if (g_tuning.feedback_mode == 1U) {
        g_telem.feedback = (int64_t)STM32F302_ADC1_ReadCurrentSense();
    } else {
        g_telem.feedback = g_telem.sim_plant_out;
    }
}

void init_pid_loop(void) {
    g_telem.main_output = 0;
    g_telem.sim_plant_out = 0;
}

void run_pid_loop(void) {
    static int64_t s_lag = 0;
    static int64_t s_lead_lag = 0;
    static int64_t s_int = 0;
    static int64_t s_diff_in = 0;
    static int64_t s_plant = 0;

    g_telem.step_in = (int64_t)g_tuning.adc_stm32_pwm + (int64_t)g_tuning.egui_pot;
    int64_t error = g_telem.step_in - g_telem.feedback;
    g_telem.error_pos = (error > 0) ? error : 0;

    int64_t u = g_telem.error_pos;
    lag(u, g_tuning.t1_lag, &s_lag, &g_telem.lag_out);
    lead(u, g_tuning.t2_lead, &s_lead_lag, &g_telem.lead_out);

    int64_t branch_sum = (g_telem.lag_out * g_tuning.k1_lag) + (g_telem.lead_out * g_tuning.k2_lead);

    if (g_tuning.enable_id != 0U) {
        integrator(u, g_tuning.t3_int, g_tuning.int_limit, &s_int, &g_telem.int_out);
        differentiator(u, g_tuning.t4_diff, &s_diff_in, &g_telem.diff_out);
        branch_sum += (g_telem.int_out * g_tuning.k3_int) + (g_telem.diff_out * g_tuning.k4_diff);
    } else {
        g_telem.int_out = 0;
        g_telem.diff_out = 0;
    }

    g_telem.main_output = branch_sum * g_tuning.k5_out;
    g_telem.pwm_duty = (uint16_t)clamp_i64(g_telem.main_output, 0, 1000);

    lag(g_telem.main_output * g_tuning.km_plant, g_tuning.tm_plant, &s_plant, &g_telem.sim_plant_out);

    /* Update Modbus local holding registers */
    g_modbus_regs[MB_REG_EGUI_POT]      = (uint16_t)g_tuning.egui_pot;
    g_modbus_regs[MB_REG_T1_LAG]        = (uint16_t)g_tuning.t1_lag;
    g_modbus_regs[MB_REG_T2_LEAD]       = (uint16_t)g_tuning.t2_lead;
    g_modbus_regs[MB_REG_T3_INT]        = (uint16_t)g_tuning.t3_int;
    g_modbus_regs[MB_REG_T4_DIFF]       = (uint16_t)g_tuning.t4_diff;
    g_modbus_regs[MB_REG_K1_LAG]        = (uint16_t)g_tuning.k1_lag;
    g_modbus_regs[MB_REG_K2_LEAD]       = (uint16_t)g_tuning.k2_lead;
    g_modbus_regs[MB_REG_K3_INT]        = (uint16_t)g_tuning.k3_int;
    g_modbus_regs[MB_REG_K4_DIFF]       = (uint16_t)g_tuning.k4_diff;
    g_modbus_regs[MB_REG_K5_OUT]        = (uint16_t)g_tuning.k5_out;
    g_modbus_regs[MB_REG_TM_PLANT]      = (uint16_t)g_tuning.tm_plant;
    g_modbus_regs[MB_REG_KM_PLANT]      = (uint16_t)g_tuning.km_plant;
    g_modbus_regs[MB_REG_ENABLE_ID]     = (uint16_t)g_tuning.enable_id;
    g_modbus_regs[MB_REG_FEEDBACK_MODE] = (uint16_t)g_tuning.feedback_mode;
    g_modbus_regs[MB_REG_PWM_DUTY]      = g_telem.pwm_duty;
    g_modbus_regs[MB_REG_ADC_PWM]       = (uint16_t)sat_i16(g_tuning.adc_stm32_pwm);
    g_modbus_regs[MB_REG_MAIN_OUTPUT]   = (uint16_t)sat_i16(g_telem.main_output);
    g_modbus_regs[MB_REG_COMM_STEP]     = g_telem.comm_step;
    g_modbus_regs[MB_REG_GATE_MASK]     = g_telem.gate_mask_6ch;
    g_modbus_regs[MB_REG_ERROR_POS]     = (uint16_t)sat_i16(g_telem.error_pos);
}

void init_can_bus(void) { }

void run_can_bus(void) {
    uint16_t rx_id = 0U;
    uint8_t rx_data[8] = {0U};
    uint8_t rx_dlc = 0U;

    while (STM32F302_CAN_PollRxStdFrame(&rx_id, rx_data, &rx_dlc)) {
        if (rx_id == CAN_ID_SETPOINT_RX && rx_dlc >= 4U) {
            g_tuning.egui_pot = read_le_i32(&rx_data[0]);
            if (rx_dlc >= 5U) {
                g_tuning.enable_id = rx_data[4];
            }
            if (rx_dlc >= 6U && (rx_data[5] == 1U || rx_data[5] == 2U)) {
                g_tuning.feedback_mode = rx_data[5];
            }
        }
    }

    int16_t adc_i16 = sat_i16(g_tuning.adc_stm32_pwm);
    int16_t out_i16 = sat_i16(g_telem.main_output);
    uint8_t tx_a[8] = {
        (uint8_t)(g_telem.pwm_duty & 0xFFU),
        (uint8_t)((g_telem.pwm_duty >> 8) & 0xFFU),
        (uint8_t)((uint16_t)adc_i16 & 0xFFU),
        (uint8_t)(((uint16_t)adc_i16 >> 8) & 0xFFU),
        (uint8_t)((uint16_t)out_i16 & 0xFFU),
        (uint8_t)(((uint16_t)out_i16 >> 8) & 0xFFU),
        g_telem.comm_step,
        g_telem.gate_mask_6ch
    };
    (void)STM32F302_CAN_SendStdFrame(CAN_ID_TELEM_A_TX, tx_a, 8U);

    int16_t lag_i16  = sat_i16(g_telem.lag_out);
    int16_t lead_i16 = sat_i16(g_telem.lead_out);
    int16_t int_i16  = sat_i16(g_telem.int_out);
    int16_t diff_i16 = sat_i16(g_telem.diff_out);
    uint8_t tx_b[8] = {
        (uint8_t)((uint16_t)lag_i16 & 0xFFU),
        (uint8_t)(((uint16_t)lag_i16 >> 8) & 0xFFU),
        (uint8_t)((uint16_t)lead_i16 & 0xFFU),
        (uint8_t)(((uint16_t)lead_i16 >> 8) & 0xFFU),
        (uint8_t)((uint16_t)int_i16 & 0xFFU),
        (uint8_t)(((uint16_t)int_i16 >> 8) & 0xFFU),
        (uint8_t)((uint16_t)diff_i16 & 0xFFU),
        (uint8_t)(((uint16_t)diff_i16 >> 8) & 0xFFU)
    };
    (void)STM32F302_CAN_SendStdFrame(CAN_ID_TELEM_B_TX, tx_b, 8U);
}

void init_usb_telem(void) { }

void run_usb_telem(void) {
    static uint8_t s_tx_frame[35];

    s_tx_frame[0] = 0xAAU;
    s_tx_frame[1] = 0x55U;
    s_tx_frame[2] = USB_CMD_TELEM_TX;
    s_tx_frame[3] = USB_TELEM_LEN;

    write_le_i32(&s_tx_frame[4],  (int32_t)g_telem.pwm_duty);
    write_le_i32(&s_tx_frame[8],  sat_i32(g_tuning.adc_stm32_pwm));
    write_le_i32(&s_tx_frame[12], sat_i32(g_telem.main_output));
    write_le_i32(&s_tx_frame[16], sat_i32(g_telem.lag_out));
    write_le_i32(&s_tx_frame[20], sat_i32(g_telem.lead_out));
    write_le_i32(&s_tx_frame[24], sat_i32(g_telem.int_out));
    write_le_i32(&s_tx_frame[28], sat_i32(g_telem.diff_out));
    s_tx_frame[32] = g_telem.gate_mask_6ch;

    uint16_t crc = crc16_lookup(&s_tx_frame[2], (uint16_t)(2U + USB_TELEM_LEN));
    s_tx_frame[33] = (uint8_t)(crc & 0xFFU);
    s_tx_frame[34] = (uint8_t)((crc >> 8) & 0xFFU);

    STM32F302_USART2_SendFrame(s_tx_frame, sizeof(s_tx_frame));
}

void init_diag_health(void) { }

void run_diag_health(void) {
    uint8_t bkin_fault = ((TIM1->SR & TIM_SR_BIF) != 0U) ? 1U : 0U;
    uint8_t moe_active = ((TIM1->BDTR & TIM_BDTR_MOE) != 0U) ? 1U : 0U;

    if (bkin_fault != 0U || moe_active == 0U) {
        g_telem.pwm_duty = 0U;
        g_telem.gate_mask_6ch = 0U;
        STM32F302_TIM1_ApplyGateAndPwm(0U, 0U);
    }

    if (g_tuning.t1_lag < 2) g_tuning.t1_lag = 2;
    if (g_tuning.t2_lead < 2) g_tuning.t2_lead = 2;
    if (g_tuning.t3_int < 2) g_tuning.t3_int = 2;
    if (g_tuning.t4_diff < 2) g_tuning.t4_diff = 2;
    if (g_tuning.tm_plant < 2) g_tuning.tm_plant = 2;
}

/* Modbus RTU RX State Parser on USART1 */
static uint8_t s_mb_buf[128];
static uint16_t s_mb_len = 0U;

void modbus_rx_byte(uint8_t byte) {
    if (s_mb_len < sizeof(s_mb_buf)) {
        s_mb_buf[s_mb_len++] = byte;
    }
}

void run_modbus_task(void) {
    if (s_mb_len < 4U) {
        return;
    }

    uint8_t addr = s_mb_buf[0];
    if (addr != MODBUS_SLAVE_ADDR) {
        s_mb_len = 0U;
        return;
    }

    uint16_t calc_crc = modbus_crc16(s_mb_buf, (uint16_t)(s_mb_len - 2U));
    uint16_t rx_crc = (uint16_t)s_mb_buf[s_mb_len - 2U] | ((uint16_t)s_mb_buf[s_mb_len - 1U] << 8U);

    if (calc_crc != rx_crc) {
        s_mb_len = 0U;
        return;
    }

    uint8_t func = s_mb_buf[1];
    uint16_t start_reg = ((uint16_t)s_mb_buf[2] << 8U) | s_mb_buf[3];
    uint16_t reg_count = ((uint16_t)s_mb_buf[4] << 8U) | s_mb_buf[5];

    static uint8_t s_mb_resp[128];
    uint16_t resp_len = 0U;

    if (func == 0x03U) { /* Read Holding Registers */
        if ((uint32_t)start_reg + (uint32_t)reg_count <= (uint32_t)MB_REG_COUNT &&
            (3U + (uint32_t)reg_count * 2U + 2U) <= sizeof(s_mb_resp)) {
            s_mb_resp[0] = MODBUS_SLAVE_ADDR;
            s_mb_resp[1] = 0x03U;
            s_mb_resp[2] = (uint8_t)(reg_count * 2U);
            resp_len = 3U;
            for (uint16_t i = 0U; i < reg_count; ++i) {
                uint16_t val = g_modbus_regs[start_reg + i];
                s_mb_resp[resp_len++] = (uint8_t)(val >> 8U);
                s_mb_resp[resp_len++] = (uint8_t)(val & 0xFFU);
            }
            uint16_t crc = modbus_crc16(s_mb_resp, resp_len);
            s_mb_resp[resp_len++] = (uint8_t)(crc & 0xFFU);
            s_mb_resp[resp_len++] = (uint8_t)(crc >> 8U);
            STM32F302_USART1_SendFrame(s_mb_resp, resp_len);
        }
    } else if (func == 0x10U) { /* Write Multiple Registers */
        uint8_t byte_count = s_mb_buf[6];
        if ((uint32_t)start_reg + (uint32_t)reg_count <= (uint32_t)MB_REG_COUNT &&
            byte_count == (reg_count * 2U) &&
            s_mb_len >= (uint16_t)(7U + byte_count + 2U)) {
            for (uint16_t i = 0U; i < reg_count; ++i) {
                uint16_t val = ((uint16_t)s_mb_buf[7U + i * 2U] << 8U) | s_mb_buf[7U + i * 2U + 1U];
                g_modbus_regs[start_reg + i] = val;
            }
            g_tuning.egui_pot      = (int32_t)g_modbus_regs[MB_REG_EGUI_POT];
            g_tuning.t1_lag        = (int64_t)g_modbus_regs[MB_REG_T1_LAG];
            g_tuning.t2_lead       = (int64_t)g_modbus_regs[MB_REG_T2_LEAD];
            g_tuning.t3_int        = (int64_t)g_modbus_regs[MB_REG_T3_INT];
            g_tuning.t4_diff       = (int64_t)g_modbus_regs[MB_REG_T4_DIFF];
            g_tuning.k1_lag        = (int64_t)g_modbus_regs[MB_REG_K1_LAG];
            g_tuning.k2_lead       = (int64_t)g_modbus_regs[MB_REG_K2_LEAD];
            g_tuning.k3_int        = (int64_t)g_modbus_regs[MB_REG_K3_INT];
            g_tuning.k4_diff       = (int64_t)g_modbus_regs[MB_REG_K4_DIFF];
            g_tuning.k5_out        = (int64_t)g_modbus_regs[MB_REG_K5_OUT];
            g_tuning.tm_plant      = (int64_t)g_modbus_regs[MB_REG_TM_PLANT];
            g_tuning.km_plant      = (int64_t)g_modbus_regs[MB_REG_KM_PLANT];
            g_tuning.enable_id     = (uint8_t)g_modbus_regs[MB_REG_ENABLE_ID];
            g_tuning.feedback_mode = (uint8_t)g_modbus_regs[MB_REG_FEEDBACK_MODE];

            s_mb_resp[0] = MODBUS_SLAVE_ADDR;
            s_mb_resp[1] = 0x10U;
            s_mb_resp[2] = (uint8_t)(start_reg >> 8U);
            s_mb_resp[3] = (uint8_t)(start_reg & 0xFFU);
            s_mb_resp[4] = (uint8_t)(reg_count >> 8U);
            s_mb_resp[5] = (uint8_t)(reg_count & 0xFFU);
            resp_len = 6U;
            uint16_t crc = modbus_crc16(s_mb_resp, resp_len);
            s_mb_resp[resp_len++] = (uint8_t)(crc & 0xFFU);
            s_mb_resp[resp_len++] = (uint8_t)(crc >> 8U);
            STM32F302_USART1_SendFrame(s_mb_resp, resp_len);
        }
    }

    s_mb_len = 0U;
}

void usb_rx_state_machine_byte(uint8_t byte) {
    static NatskaUsbState_t s_state = NATSKA_RX_SOF1;
    static uint8_t s_cmd = 0U;
    static uint8_t s_len = 0U;
    static uint8_t s_idx = 0U;
    static uint8_t s_buf[64];
    static uint8_t s_crc_lo = 0U;
    static uint8_t s_check[64];

    switch (s_state) {
        case NATSKA_RX_SOF1:
            if (byte == 0xAAU) s_state = NATSKA_RX_SOF2;
            break;
        case NATSKA_RX_SOF2:
            s_state = (byte == 0x55U) ? NATSKA_RX_CMD : NATSKA_RX_SOF1;
            break;
        case NATSKA_RX_CMD:
            s_cmd = byte;
            s_state = NATSKA_RX_LEN;
            break;
        case NATSKA_RX_LEN:
            s_len = byte;
            s_idx = 0U;
            s_state = (s_len > 0U && s_len <= 60U) ? NATSKA_RX_PAYLOAD : NATSKA_RX_SOF1;
            break;
        case NATSKA_RX_PAYLOAD:
            s_buf[s_idx++] = byte;
            if (s_idx >= s_len) s_state = NATSKA_RX_CRC_LO;
            break;
        case NATSKA_RX_CRC_LO:
            s_crc_lo = byte;
            s_state = NATSKA_RX_CRC_HI;
            break;
        case NATSKA_RX_CRC_HI: {
            uint16_t rx_crc = (uint16_t)s_crc_lo | ((uint16_t)byte << 8);
            s_check[0] = s_cmd;
            s_check[1] = s_len;
            for (uint8_t i = 0U; i < s_len; ++i) {
                s_check[2U + i] = s_buf[i];
            }
            if (rx_crc == crc16_lookup(s_check, (uint16_t)(2U + s_len)) &&
                s_cmd == USB_CMD_TUNING_RX &&
                s_len >= 50U) {
                g_tuning.egui_pot      = read_le_i32(&s_buf[0]);
                g_tuning.t1_lag        = (int64_t)read_le_i32(&s_buf[4]);
                g_tuning.t2_lead       = (int64_t)read_le_i32(&s_buf[8]);
                g_tuning.t3_int        = (int64_t)read_le_i32(&s_buf[12]);
                g_tuning.t4_diff       = (int64_t)read_le_i32(&s_buf[16]);
                g_tuning.k1_lag        = (int64_t)read_le_i32(&s_buf[20]);
                g_tuning.k2_lead       = (int64_t)read_le_i32(&s_buf[24]);
                g_tuning.k3_int        = (int64_t)read_le_i32(&s_buf[28]);
                g_tuning.k4_diff       = (int64_t)read_le_i32(&s_buf[32]);
                g_tuning.k5_out        = (int64_t)read_le_i32(&s_buf[36]);
                g_tuning.tm_plant      = (int64_t)read_le_i32(&s_buf[40]);
                g_tuning.km_plant      = (int64_t)read_le_i32(&s_buf[44]);
                g_tuning.enable_id     = s_buf[48];
                if (s_buf[49] == 1U || s_buf[49] == 2U) {
                    g_tuning.feedback_mode = s_buf[49];
                }
            }
            s_state = NATSKA_RX_SOF1;
            break;
        }
        default:
            s_state = NATSKA_RX_SOF1;
            break;
    }
}