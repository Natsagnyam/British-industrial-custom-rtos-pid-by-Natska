#ifndef STM32F302_HW_H_
#define STM32F302_HW_H_

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    ADC_CH_POT_PB1 = 0,
    ADC_CH_CURR_PA0,
    ADC_CH_VBUS_PA1,
    ADC_CH_BEMF1_PC3,
    ADC_CH_BEMF2_PB0,
    ADC_CH_BEMF3_PA7,
    ADC_SCAN_COUNT
} AdcScanSlot_t;

void STM32F302_Timers_ADC_Init(void);
void STM32F302_USART2_Init(uint32_t pclk1_hz, uint32_t baud);
void STM32F302_USART2_SendFrame(const uint8_t *buf, uint16_t len);
void STM32F302_USART1_Init(uint32_t pclk2_hz, uint32_t baud);
void STM32F302_USART1_SendFrame(const uint8_t *buf, uint16_t len);
void STM32F302_CAN_Init_500k(void);
bool STM32F302_CAN_SendStdFrame(uint16_t std_id, const uint8_t *data, uint8_t dlc);
bool STM32F302_CAN_PollRxStdFrame(uint16_t *std_id, uint8_t *data, uint8_t *dlc);
void STM32F302_TIM1_ApplyGateAndPwm(uint8_t gate_mask_6ch, uint16_t pwm_duty);
uint8_t STM32F302_ReadHallState(void);
int32_t STM32F302_ADC1_ReadPotRaw(void);
int32_t STM32F302_ADC1_ReadCurrentSense(void);
int32_t STM32F302_ADC1_ReadBemfPhase(uint8_t phase_idx);

#endif /* STM32F302_HW_H_ */