// ### `stm32/src/stm32f302_hw.c`

#include "stm32f302x8.h"
#include "stm32f302_hw.h"
#include "bldc_pid_can.h"
#include "MultiTasking_BLDC.h"

static volatile uint16_t s_adc1_dma_buf[ADC_SCAN_COUNT] = {0U};

/* Static power-of-two TX ring buffer for non-blocking USART2 output */
#define USART2_TX_BUF_SIZE 256U
#define USART2_TX_MASK     (USART2_TX_BUF_SIZE - 1U)

static uint8_t s_usart2_tx_buf[USART2_TX_BUF_SIZE];
static volatile uint16_t s_usart2_tx_head = 0U;
static volatile uint16_t s_usart2_tx_tail = 0U;

/* Static power-of-two TX ring buffer for non-blocking USART1 Modbus RTU output */
#define USART1_TX_BUF_SIZE 256U
#define USART1_TX_MASK     (USART1_TX_BUF_SIZE - 1U)

static uint8_t s_usart1_tx_buf[USART1_TX_BUF_SIZE];
static volatile uint16_t s_usart1_tx_head = 0U;
static volatile uint16_t s_usart1_tx_tail = 0U;

/* TIM1 ARR for 20 kHz PWM assuming 64 MHz APB2 timer clock: 64,000,000 / 20,000 - 1 = 3199 */
#define TIM1_PWM_ARR 3199U

static void gpio_init_ihm07m1(void) {
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_GPIOBEN | RCC_AHBENR_GPIOCEN;

    /* PA8 (TIM1_CH1), PA9 (TIM1_CH2), PA10 (TIM1_CH3) -> AF6 Push-Pull High-Speed */
    GPIOA->MODER &= ~((3U << (8U * 2U)) | (3U << (9U * 2U)) | (3U << (10U * 2U)));
    GPIOA->MODER |=  ((2U << (8U * 2U)) | (2U << (9U * 2U)) | (2U << (10U * 2U)));
    GPIOA->OSPEEDR |= ((3U << (8U * 2U)) | (3U << (9U * 2U)) | (3U << (10U * 2U)));
    GPIOA->AFR[1] &= ~((0xFU << ((8U - 8U) * 4U)) | (0xFU << ((9U - 8U) * 4U)) | (0xFU << ((10U - 8U) * 4U)));
    GPIOA->AFR[1] |=  ((6U   << ((8U - 8U) * 4U)) | (6U   << ((9U - 8U) * 4U)) | (6U   << ((10U - 8U) * 4U)));

    /* PA6 -> TIM1_BKIN (AF6) for L6230 DIAG/EN fault shutdown */
    GPIOA->MODER &= ~(3U << (6U * 2U));
    GPIOA->MODER |=  (2U << (6U * 2U));
    GPIOA->AFR[0] &= ~(0xFU << (6U * 4U));
    GPIOA->AFR[0] |=  (6U   << (6U * 4U));

    /* PC10 (EN1), PC11 (EN2), PC12 (EN3) -> GPIO Push-Pull Output, initially LOW (Hi-Z) */
    GPIOC->BSRR = (GPIO_BSRR_BR_10 | GPIO_BSRR_BR_11 | GPIO_BSRR_BR_12);
    GPIOC->MODER &= ~((3U << (10U * 2U)) | (3U << (11U * 2U)) | (3U << (12U * 2U)));
    GPIOC->MODER |=  ((1U << (10U * 2U)) | (1U << (11U * 2U)) | (1U << (12U * 2U)));
    GPIOC->OSPEEDR |= ((3U << (10U * 2U)) | (3U << (11U * 2U)) | (3U << (12U * 2U)));

    /* Hall Inputs: PA15 (H1), PB3 (H2), PB10 (H3) -> Digital Input */
    GPIOA->MODER &= ~(3U << (15U * 2U));
    GPIOB->MODER &= ~((3U << (3U * 2U)) | (3U << (10U * 2U)));

    /* Analog Inputs: PA0, PA1, PA7, PB0, PB1, PC3 -> Analog Mode */
    GPIOA->MODER |= (3U << (0U * 2U)) | (3U << (1U * 2U)) | (3U << (7U * 2U));
    GPIOB->MODER |= (3U << (0U * 2U)) | (3U << (1U * 2U));
    GPIOC->MODER |= (3U << (3U * 2U));
}

static void tim1_init_pwm(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    TIM1->CR1  = 0U;
    TIM1->PSC  = 0U;
    TIM1->ARR  = TIM1_PWM_ARR;
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;

    TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;

    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM1->BDTR = TIM_BDTR_BKE | TIM_BDTR_AOE | TIM_BDTR_MOE;

    TIM1->CR1 |= TIM_CR1_ARPE;
    TIM1->EGR  = TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
}

static void adc1_dma_init(void) {
    RCC->AHBENR |= RCC_AHBENR_DMA1EN | RCC_AHBENR_ADC1EN;

    ADC1_COMMON->CCR &= ~ADC_CCR_CKMODE;
    ADC1_COMMON->CCR |=  ADC_CCR_CKMODE_0;

    ADC1->CR &= ~ADC_CR_ADVREGEN;
    ADC1->CR |=  ADC_CR_ADVREGEN_0;
    for (volatile uint32_t d = 0U; d < 2000U; ++d) { __NOP(); }

    ADC1->CR &= ~ADC_CR_ADCALDIF;
    ADC1->CR |=  ADC_CR_ADCAL;
    while ((ADC1->CR & ADC_CR_ADCAL) != 0U) {}

    DMA1_Channel1->CCR   = 0U;
    DMA1_Channel1->CPAR  = (uint32_t)(&(ADC1->DR));
    DMA1_Channel1->CMAR  = (uint32_t)s_adc1_dma_buf;
    DMA1_Channel1->CNDTR = ADC_SCAN_COUNT;
    DMA1_Channel1->CCR   = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_EN;

    ADC1->CFGR = ADC_CFGR_CONT | ADC_CFGR_DMAEN | ADC_CFGR_DMACFG;

    ADC1->SQR1 = ((ADC_SCAN_COUNT - 1U) << ADC_SQR1_L_Pos) |
                 (12U << ADC_SQR1_SQ1_Pos) |
                 (1U  << ADC_SQR1_SQ2_Pos) |
                 (2U  << ADC_SQR1_SQ3_Pos) |
                 (9U  << ADC_SQR1_SQ4_Pos);
    ADC1->SQR2 = (11U << ADC_SQR2_SQ5_Pos) |
                 (15U << ADC_SQR2_SQ6_Pos);

    ADC1->SMPR1 = (4U << ADC_SMPR1_SMP1_Pos) | (4U << ADC_SMPR1_SMP2_Pos) | (4U << ADC_SMPR1_SMP9_Pos);
    ADC1->SMPR2 = (4U << ADC_SMPR2_SMP11_Pos) | (4U << ADC_SMPR2_SMP12_Pos) | (4U << ADC_SMPR2_SMP15_Pos);

    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    while ((ADC1->ISR & ADC_ISR_ADRDY) == 0U) {}
    ADC1->CR |= ADC_CR_ADSTART;
}

void STM32F302_USART2_Init(uint32_t pclk1_hz, uint32_t baud) {
    RCC->AHBENR  |= RCC_AHBENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    s_usart2_tx_head = 0U;
    s_usart2_tx_tail = 0U;

    GPIOA->MODER &= ~((3U << (2U * 2U)) | (3U << (3U * 2U)));
    GPIOA->MODER |=  ((2U << (2U * 2U)) | (2U << (3U * 2U)));
    GPIOA->OSPEEDR |= ((3U << (2U * 2U)) | (3U << (3U * 2U)));
    GPIOA->AFR[0] &= ~((0xFU << (2U * 4U)) | (0xFU << (3U * 4U)));
    GPIOA->AFR[0] |=  ((7U   << (2U * 4U)) | (7U   << (3U * 4U)));

    USART2->CR1 = 0U;
    USART2->BRR = (uint16_t)((pclk1_hz + (baud / 2U)) / baud);
    USART2->ICR = USART2_ICR_ORECF | USART2_ICR_FECF | USART2_ICR_NECF;
    USART2->CR1 = USART2_CR1_TE | USART2_CR1_RE | USART2_CR1_RXNEIE | USART2_CR1_UE;

    NVIC_SetPriority(USART2_IRQn, 3U);
    NVIC_EnableIRQ(USART2_IRQn);
}

void STM32F302_USART2_SendFrame(const uint8_t *buf, uint16_t len) {
    if (buf == 0 || len == 0U) {
        return;
    }

    USART2->CR1 &= ~USART2_CR1_TXEIE;
    uint16_t head = s_usart2_tx_head;
    uint16_t tail = s_usart2_tx_tail;

    for (uint16_t i = 0U; i < len; ++i) {
        uint16_t next_head = (uint16_t)((head + 1U) & USART2_TX_MASK);
        if (next_head == tail) {
            break;
        }
        s_usart2_tx_buf[head] = buf[i];
        head = next_head;
    }

    s_usart2_tx_head = head;
    if (s_usart2_tx_head != s_usart2_tx_tail) {
        USART2->CR1 |= USART2_CR1_TXEIE;
    }
}

void USART2_IRQHandler(void) {
    uint32_t isr = USART2->ISR;
    uint32_t cr1 = USART2->CR1;

    if ((isr & USART2_ISR_ORE) != 0U) {
        USART2->ICR = USART2_ICR_ORECF;
    }

    if ((isr & USART2_ISR_RXNE) != 0U) {
        uint8_t rx_byte = (uint8_t)(USART2->RDR & 0xFFU);
        usb_rx_state_machine_byte(rx_byte);
    }

    if (((isr & USART2_ISR_TXE) != 0U) && ((cr1 & USART2_CR1_TXEIE) != 0U)) {
        if (s_usart2_tx_tail != s_usart2_tx_head) {
            USART2->TDR = (uint16_t)s_usart2_tx_buf[s_usart2_tx_tail];
            s_usart2_tx_tail = (uint16_t)((s_usart2_tx_tail + 1U) & USART2_TX_MASK);
        }
        if (s_usart2_tx_tail == s_usart2_tx_head) {
            USART2->CR1 &= ~USART2_CR1_TXEIE;
        }
    }
}

/* USART1 on PB6 (TX) / PB7 (RX), AF7 for Modbus RTU */
void STM32F302_USART1_Init(uint32_t pclk2_hz, uint32_t baud) {
    RCC->AHBENR  |= RCC_AHBENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    s_usart1_tx_head = 0U;
    s_usart1_tx_tail = 0U;

    GPIOB->MODER &= ~((3U << (6U * 2U)) | (3U << (7U * 2U)));
    GPIOB->MODER |=  ((2U << (6U * 2U)) | (2U << (7U * 2U)));
    GPIOB->OSPEEDR |= ((3U << (6U * 2U)) | (3U << (7U * 2U)));
    GPIOB->AFR[0] &= ~((0xFU << (6U * 4U)) | (0xFU << (7U * 4U)));
    GPIOB->AFR[0] |=  ((7U   << (6U * 4U)) | (7U   << (7U * 4U)));

    USART1->CR1 = 0U;
    USART1->BRR = (uint16_t)((pclk2_hz + (baud / 2U)) / baud);
    USART1->ICR = USART1_ICR_ORECF | USART1_ICR_FECF | USART1_ICR_NECF;
    USART1->CR1 = USART1_CR1_TE | USART1_CR1_RE | USART1_CR1_RXNEIE | USART1_CR1_UE;

    NVIC_SetPriority(USART1_IRQn, 4U);
    NVIC_EnableIRQ(USART1_IRQn);
}

void STM32F302_USART1_SendFrame(const uint8_t *buf, uint16_t len) {
    if (buf == 0 || len == 0U) {
        return;
    }

    USART1->CR1 &= ~USART1_CR1_TXEIE;
    uint16_t head = s_usart1_tx_head;
    uint16_t tail = s_usart1_tx_tail;

    for (uint16_t i = 0U; i < len; ++i) {
        uint16_t next_head = (uint16_t)((head + 1U) & USART1_TX_MASK);
        if (next_head == tail) {
            break;
        }
        s_usart1_tx_buf[head] = buf[i];
        head = next_head;
    }

    s_usart1_tx_head = head;
    if (s_usart1_tx_head != s_usart1_tx_tail) {
        USART1->CR1 |= USART1_CR1_TXEIE;
    }
}

void USART1_IRQHandler(void) {
    uint32_t isr = USART1->ISR;
    uint32_t cr1 = USART1->CR1;

    if ((isr & USART1_ISR_ORE) != 0U) {
        USART1->ICR = USART1_ICR_ORECF;
    }

    if ((isr & USART1_ISR_RXNE) != 0U) {
        uint8_t rx_byte = (uint8_t)(USART1->RDR & 0xFFU);
        modbus_rx_byte(rx_byte);
    }

    if (((isr & USART1_ISR_TXE) != 0U) && ((cr1 & USART1_CR1_TXEIE) != 0U)) {
        if (s_usart1_tx_tail != s_usart1_tx_head) {
            USART1->TDR = (uint16_t)s_usart1_tx_buf[s_usart1_tx_tail];
            s_usart1_tx_tail = (uint16_t)((s_usart1_tx_tail + 1U) & USART1_TX_MASK);
        }
        if (s_usart1_tx_tail == s_usart1_tx_head) {
            USART1->CR1 &= ~USART1_CR1_TXEIE;
        }
    }
}

/* bxCAN 500 kbps on PB8 (RX) / PB9 (TX), AF9, 32 MHz PCLK1:
 * BRP = 3 (div 4 -> 8 MHz tq), BS1 = 11 (12 tq), BS2 = 2 (3 tq), SJW = 0 (1 tq)
 * Bit time = (1 + 12 + 3) tq = 16 tq -> 8 MHz / 16 = 500 kbps
 */
void STM32F302_CAN_Init_500k(void) {
    RCC->AHBENR  |= RCC_AHBENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_CANEN;

    GPIOB->MODER &= ~((3U << (8U * 2U)) | (3U << (9U * 2U)));
    GPIOB->MODER |=  ((2U << (8U * 2U)) | (2U << (9U * 2U)));
    GPIOB->OSPEEDR |= ((3U << (8U * 2U)) | (3U << (9U * 2U)));
    GPIOB->AFR[1] &= ~((0xFU << ((8U - 8U) * 4U)) | (0xFU << ((9U - 8U) * 4U)));
    GPIOB->AFR[1] |=  ((9U   << ((8U - 8U) * 4U)) | (9U   << ((9U - 8U) * 4U)));

    /* Exit sleep mode and enter initialization mode */
    CAN->MCR &= ~CAN_MCR_SLEEP;
    CAN->MCR |=  CAN_MCR_INRQ;
    while ((CAN->MSR & CAN_MSR_INAK) == 0U) {}

    /* Automatic bus-off recovery, normal (non-loopback, non-silent) mode */
    CAN->MCR = (CAN->MCR & ~(CAN_MCR_LBKM | CAN_MCR_SILM)) | CAN_MCR_ABOM | CAN_MCR_INRQ;

    /* 500 kbps bit timing */
    CAN->BTR = (0U  << CAN_BTR_SJW_Pos) |
               (11U << CAN_BTR_TS1_Pos) |
               (2U  << CAN_BTR_TS2_Pos) |
               (3U  << CAN_BTR_BRP_Pos);

    /* Configure Filter Bank 0: 32-bit mask mode accepting all frames into FIFO 0 */
    CAN->FMR |= CAN_FMR_FINIT;
    CAN->FA1R &= ~CAN_FA1R_FACT0;
    CAN->FS1R |=  CAN_FS1R_FSC0;
    CAN->FM1R &= ~CAN_FM1R_FBM0;
    CAN->FFA1R &= ~CAN_FFA1R_FFA0;
    CAN->sFilterRegister[0].FR1 = 0x00000000U;
    CAN->sFilterRegister[0].FR2 = 0x00000000U;
    CAN->FA1R |= CAN_FA1R_FACT0;
    CAN->FMR &= ~CAN_FMR_FINIT;

    /* Leave initialization mode and wait for normal bus synchronization */
    CAN->MCR &= ~CAN_MCR_INRQ;
    while ((CAN->MSR & CAN_MSR_INAK) != 0U) {}
}

bool STM32F302_CAN_SendStdFrame(uint16_t std_id, const uint8_t *data, uint8_t dlc) {
    if (data == 0 || dlc > 8U) {
        return false;
    }

    uint32_t mb = 0U;
    if ((CAN->TSR & CAN_TSR_TME0) != 0U) {
        mb = 0U;
    } else if ((CAN->TSR & CAN_TSR_TME1) != 0U) {
        mb = 1U;
    } else if ((CAN->TSR & CAN_TSR_TME2) != 0U) {
        mb = 2U;
    } else {
        return false;
    }

    CAN->sTxMailBox[mb].TIR  = 0U;
    CAN->sTxMailBox[mb].TDTR = (uint32_t)(dlc & 0x0FU);
    CAN->sTxMailBox[mb].TDLR = ((uint32_t)data[0])        |
                               ((uint32_t)data[1] << 8)  |
                               ((uint32_t)data[2] << 16) |
                               ((uint32_t)data[3] << 24);
    CAN->sTxMailBox[mb].TDHR = ((uint32_t)data[4])        |
                               ((uint32_t)data[5] << 8)  |
                               ((uint32_t)data[6] << 16) |
                               ((uint32_t)data[7] << 24);
    CAN->sTxMailBox[mb].TIR  = ((uint32_t)(std_id & 0x7FFU) << CAN_TI0R_STID_Pos) | CAN_TI0R_TXRQ;
    return true;
}

bool STM32F302_CAN_PollRxStdFrame(uint16_t *std_id, uint8_t *data, uint8_t *dlc) {
    if ((CAN->RF0R & CAN_RF0R_FMP0) == 0U) {
        return false;
    }

    uint8_t n = (uint8_t)(CAN->sFIFOMailBox[0].RDTR & CAN_RDT0R_DLC);
    if (n > 8U) {
        n = 8U;
    }

    if (std_id != 0) {
        *std_id = (uint16_t)((CAN->sFIFOMailBox[0].RIR >> CAN_RI0R_STID_Pos) & 0x7FFU);
    }
    if (dlc != 0) {
        *dlc = n;
    }

    uint32_t lo = CAN->sFIFOMailBox[0].RDLR;
    uint32_t hi = CAN->sFIFOMailBox[0].RDHR;
    if (data != 0) {
        for (uint8_t i = 0U; i < n; ++i) {
            if (i < 4U) {
                data[i] = (uint8_t)((lo >> (i * 8U)) & 0xFFU);
            } else {
                data[i] = (uint8_t)((hi >> ((i - 4U) * 8U)) & 0xFFU);
            }
        }
    }

    CAN->RF0R |= CAN_RF0R_RFOM0;
    return true;
}

void STM32F302_Timers_ADC_Init(void) {
    gpio_init_ihm07m1();
    tim1_init_pwm();
    adc1_dma_init();
    STM32F302_USART2_Init(32000000U, 115200U);
    STM32F302_USART1_Init(64000000U, 115200U);
    STM32F302_CAN_Init_500k();

    SysTick_Config(64000000U / 1000U);
}

void SysTick_Handler(void) {
    MultiTask_Tick1ms_ISR();
}

void STM32F302_TIM1_ApplyGateAndPwm(uint8_t gate_mask_6ch, uint16_t pwm_duty) {
    if (pwm_duty > 1000U) {
        pwm_duty = 1000U;
    }
    uint32_t ccr_val = ((uint32_t)pwm_duty * TIM1_PWM_ARR) / 1000U;

    uint32_t en_set   = 0U;
    uint32_t en_reset = 0U;

    if ((gate_mask_6ch & (1U << 0)) != 0U) {
        TIM1->CCR1 = ccr_val;
        en_set |= GPIO_BSRR_BS_10;
    } else if ((gate_mask_6ch & (1U << 3)) != 0U) {
        TIM1->CCR1 = 0U;
        en_set |= GPIO_BSRR_BS_10;
    } else {
        TIM1->CCR1 = 0U;
        en_reset |= GPIO_BSRR_BR_10;
    }

    if ((gate_mask_6ch & (1U << 1)) != 0U) {
        TIM1->CCR2 = ccr_val;
        en_set |= GPIO_BSRR_BS_11;
    } else if ((gate_mask_6ch & (1U << 4)) != 0U) {
        TIM1->CCR2 = 0U;
        en_set |= GPIO_BSRR_BS_11;
    } else {
        TIM1->CCR2 = 0U;
        en_reset |= GPIO_BSRR_BR_11;
    }

    if ((gate_mask_6ch & (1U << 2)) != 0U) {
        TIM1->CCR3 = ccr_val;
        en_set |= GPIO_BSRR_BS_12;
    } else if ((gate_mask_6ch & (1U << 5)) != 0U) {
        TIM1->CCR3 = 0U;
        en_set |= GPIO_BSRR_BS_12;
    } else {
        TIM1->CCR3 = 0U;
        en_reset |= GPIO_BSRR_BR_12;
    }

    GPIOC->BSRR = en_reset;
    GPIOC->BSRR = en_set;
}

uint8_t STM32F302_ReadHallState(void) {
    uint8_t h1 = (uint8_t)((GPIOA->IDR >> 15U) & 1U);
    uint8_t h2 = (uint8_t)((GPIOB->IDR >> 3U)  & 1U);
    uint8_t h3 = (uint8_t)((GPIOB->IDR >> 10U) & 1U);
    return (uint8_t)(h1 | (h2 << 1U) | (h3 << 2U));
}

int32_t STM32F302_ADC1_ReadPotRaw(void) {
    return ((int32_t)s_adc1_dma_buf[ADC_CH_POT_PB1] * 1000) / 4095;
}

int32_t STM32F302_ADC1_ReadCurrentSense(void) {
    return ((int32_t)s_adc1_dma_buf[ADC_CH_CURR_PA0] * 1000) / 4095;
}

int32_t STM32F302_ADC1_ReadBemfPhase(uint8_t phase_idx) {
    switch (phase_idx) {
        case 0U: return (int32_t)s_adc1_dma_buf[ADC_CH_BEMF1_PC3];
        case 1U: return (int32_t)s_adc1_dma_buf[ADC_CH_BEMF2_PB0];
        default: return (int32_t)s_adc1_dma_buf[ADC_CH_BEMF3_PA7];
    }
}



