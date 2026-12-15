#ifndef STM32F302X8_H_
#define STM32F302X8_H_

#include <stdint.h>

#define __IO volatile

typedef enum {
    NonMaskableInt_IRQn   = -14,
    HardFault_IRQn        = -13,
    MemoryManagement_IRQn = -12,
    BusFault_IRQn         = -11,
    UsageFault_IRQn       = -10,
    SVCall_IRQn           = -5,
    DebugMonitor_IRQn     = -4,
    PendSV_IRQn           = -2,
    SysTick_IRQn          = -1,
    WWDG_IRQn             = 0,
    USART1_IRQn           = 37,
    USART2_IRQn           = 38,
    CAN_TX_IRQn           = 19,
    CAN_RX0_IRQn          = 20,
    CAN_RX1_IRQn          = 21,
    CAN_SCE_IRQn          = 22
} IRQn_Type;

#define SCS_BASE            (0xE000E000UL)
#define NVIC_BASE           (SCS_BASE + 0x0100UL)
#define SysTick_BASE        (SCS_BASE + 0xE010UL)
#define NVIC_ISER_BASE      (NVIC_BASE + 0x000UL)
#define NVIC_IPR_BASE       (NVIC_BASE + 0x300UL)

static inline void __NOP(void) {
    __asm volatile ("nop");
}

static inline void NVIC_SetPriority(IRQn_Type IRQn, uint32_t priority) {
    if ((int32_t)IRQn >= 0) {
        volatile uint8_t *ipr = (volatile uint8_t *)(NVIC_IPR_BASE + (uint32_t)IRQn);
        *ipr = (uint8_t)((priority << 4U) & 0xFFU);
    } else {
        volatile uint8_t *shpr = (volatile uint8_t *)(SCS_BASE + 0xD18UL + (((uint32_t)IRQn) & 0xFU) - 4UL);
        *shpr = (uint8_t)((priority << 4U) & 0xFFU);
    }
}

static inline void NVIC_EnableIRQ(IRQn_Type IRQn) {
    if ((int32_t)IRQn >= 0) {
        volatile uint32_t *iser = (volatile uint32_t *)(NVIC_ISER_BASE + (((uint32_t)IRQn >> 5U) * 4U));
        *iser = (1UL << ((uint32_t)IRQn & 0x1FUL));
    }
}

static inline uint32_t SysTick_Config(uint32_t ticks) {
    if ((ticks - 1UL) > 0xFFFFFFUL) {
        return 1UL;
    }
    volatile uint32_t *LOAD = (volatile uint32_t *)(SysTick_BASE + 0x04UL);
    volatile uint32_t *VAL  = (volatile uint32_t *)(SysTick_BASE + 0x08UL);
    volatile uint32_t *CTRL = (volatile uint32_t *)(SysTick_BASE + 0x00UL);
    *LOAD = ticks - 1UL;
    *VAL  = 0UL;
    *CTRL = (1UL << 2U) | (1UL << 1U) | (1UL << 0U);
    return 0UL;
}

typedef struct {
    __IO uint32_t MODER;
    __IO uint32_t OTYPER;
    __IO uint32_t OSPEEDR;
    __IO uint32_t PUPDR;
    __IO uint32_t IDR;
    __IO uint32_t ODR;
    __IO uint32_t BSRR;
    __IO uint32_t LCKR;
    __IO uint32_t AFR[2];
    __IO uint32_t BRR;
} GPIO_TypeDef;

typedef struct {
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t SMCR;
    __IO uint32_t DIER;
    __IO uint32_t SR;
    __IO uint32_t EGR;
    __IO uint32_t CCMR1;
    __IO uint32_t CCMR2;
    __IO uint32_t CCER;
    __IO uint32_t CNT;
    __IO uint32_t PSC;
    __IO uint32_t ARR;
    __IO uint32_t RCR;
    __IO uint32_t CCR1;
    __IO uint32_t CCR2;
    __IO uint32_t CCR3;
    __IO uint32_t CCR4;
    __IO uint32_t BDTR;
    __IO uint32_t DCR;
    __IO uint32_t DMAR;
    __IO uint32_t CCMR3;
    __IO uint32_t CCR5;
    __IO uint32_t CCR6;
} TIM_TypeDef;

typedef struct {
    __IO uint32_t ISR;
    __IO uint32_t IER;
    __IO uint32_t CR;
    __IO uint32_t CFGR;
    __IO uint32_t RESERVED0;
    __IO uint32_t SMPR1;
    __IO uint32_t SMPR2;
    __IO uint32_t RESERVED1;
    __IO uint32_t TR1;
    __IO uint32_t TR2;
    __IO uint32_t TR3;
    __IO uint32_t RESERVED2;
    __IO uint32_t SQR1;
    __IO uint32_t SQR2;
    __IO uint32_t SQR3;
    __IO uint32_t SQR4;
    __IO uint32_t DR;
    __IO uint32_t RESERVED3[2];
    __IO uint32_t JSQR;
    __IO uint32_t RESERVED4[4];
    __IO uint32_t OFR1;
    __IO uint32_t OFR2;
    __IO uint32_t OFR3;
    __IO uint32_t OFR4;
    __IO uint32_t RESERVED5[4];
    __IO uint32_t JDR1;
    __IO uint32_t JDR2;
    __IO uint32_t JDR3;
    __IO uint32_t JDR4;
    __IO uint32_t RESERVED6[4];
    __IO uint32_t AWD2CR;
    __IO uint32_t AWD3CR;
    __IO uint32_t RESERVED7[2];
    __IO uint32_t DIFSEL;
    __IO uint32_t CALFACT;
} ADC_TypeDef;

typedef struct {
    __IO uint32_t CSR;
    __IO uint32_t RESERVED0;
    __IO uint32_t CCR;
} ADC_Common_TypeDef;

typedef struct {
    __IO uint32_t CCR;
    __IO uint32_t CNDTR;
    __IO uint32_t CPAR;
    __IO uint32_t CMAR;
} DMA_Channel_TypeDef;

typedef struct {
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t CR3;
    __IO uint32_t BRR;
    __IO uint32_t GTPR;
    __IO uint32_t RTOR;
    __IO uint32_t RQR;
    __IO uint32_t ISR;
    __IO uint32_t ICR;
    __IO uint32_t RDR;
    __IO uint32_t TDR;
} USART_TypeDef;

typedef struct {
    __IO uint32_t TIR;
    __IO uint32_t TDTR;
    __IO uint32_t TDLR;
    __IO uint32_t TDHR;
} CAN_TxMailBox_TypeDef;

typedef struct {
    __IO uint32_t RIR;
    __IO uint32_t RDTR;
    __IO uint32_t RDLR;
    __IO uint32_t RDHR;
} CAN_FIFOMailBox_TypeDef;

typedef struct {
    __IO uint32_t FR1;
    __IO uint32_t FR2;
} CAN_FilterRegister_TypeDef;

typedef struct {
    __IO uint32_t MCR;
    __IO uint32_t MSR;
    __IO uint32_t TSR;
    __IO uint32_t RF0R;
    __IO uint32_t RF1R;
    __IO uint32_t IER;
    __IO uint32_t ESR;
    __IO uint32_t BTR;
    uint32_t      RESERVED0[88];
    __IO uint32_t FMR;
    __IO uint32_t FM1R;
    uint32_t      RESERVED1;
    __IO uint32_t FS1R;
    uint32_t      RESERVED2;
    __IO uint32_t FFA1R;
    uint32_t      RESERVED3;
    __IO uint32_t FA1R;
    uint32_t      RESERVED4[8];
    CAN_FilterRegister_TypeDef sFilterRegister[28];
    uint32_t      RESERVED5[168];
    CAN_TxMailBox_TypeDef sTxMailBox[3];
    CAN_FIFOMailBox_TypeDef sFIFOMailBox[2];
} CAN_TypeDef;

typedef struct {
    __IO uint32_t CR;
    __IO uint32_t CFGR;
    __IO uint32_t CIR;
    __IO uint32_t APB2RSTR;
    __IO uint32_t APB1RSTR;
    __IO uint32_t AHBENR;
    __IO uint32_t APB2ENR;
    __IO uint32_t APB1ENR;
    __IO uint32_t BDCR;
    __IO uint32_t CSR;
    __IO uint32_t AHBRSTR;
    __IO uint32_t CFGR2;
    __IO uint32_t CFGR3;
} RCC_TypeDef;

#define PERIPH_BASE         (0x40000000UL)
#define APB1PERIPH_BASE     PERIPH_BASE
#define APB2PERIPH_BASE     (PERIPH_BASE + 0x00010000UL)
#define AHB1PERIPH_BASE     (PERIPH_BASE + 0x00020000UL)
#define AHB2PERIPH_BASE     (PERIPH_BASE + 0x08000000UL)

#define USART2_BASE         (APB1PERIPH_BASE + 0x4400UL)
#define CAN_BASE            (APB1PERIPH_BASE + 0x6400UL)

#define TIM1_BASE           (APB2PERIPH_BASE + 0x2C00UL)
#define USART1_BASE         (APB2PERIPH_BASE + 0x3800UL)

#define DMA1_BASE           (AHB1PERIPH_BASE + 0x0000UL)
#define DMA1_Channel1_BASE  (DMA1_BASE + 0x0008UL)
#define RCC_BASE            (AHB1PERIPH_BASE + 0x1000UL)

#define GPIOA_BASE          (AHB2PERIPH_BASE + 0x0000UL)
#define GPIOB_BASE          (AHB2PERIPH_BASE + 0x0400UL)
#define GPIOC_BASE          (AHB2PERIPH_BASE + 0x0800UL)
#define ADC1_BASE           (AHB2PERIPH_BASE + 0x08000000UL)
#define ADC1_COMMON_BASE    (ADC1_BASE + 0x0300UL)

#define GPIOA               ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB               ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC               ((GPIO_TypeDef *)GPIOC_BASE)
#define RCC                 ((RCC_TypeDef *)RCC_BASE)
#define TIM1                ((TIM_TypeDef *)TIM1_BASE)
#define ADC1                ((ADC_TypeDef *)ADC1_BASE)
#define ADC1_COMMON         ((ADC_Common_TypeDef *)ADC1_COMMON_BASE)
#define DMA1_Channel1       ((DMA_Channel_TypeDef *)DMA1_Channel1_BASE)
#define USART1              ((USART_TypeDef *)USART1_BASE)
#define USART2              ((USART_TypeDef *)USART2_BASE)
#define CAN                 ((CAN_TypeDef *)CAN_BASE)

/* RCC bits */
#define RCC_AHBENR_DMA1EN   (1UL << 0U)
#define RCC_AHBENR_GPIOAEN  (1UL << 17U)
#define RCC_AHBENR_GPIOBEN  (1UL << 18U)
#define RCC_AHBENR_GPIOCEN  (1UL << 19U)
#define RCC_AHBENR_ADC1EN   (1UL << 28U)

#define RCC_APB2ENR_TIM1EN   (1UL << 11U)
#define RCC_APB2ENR_USART1EN (1UL << 14U)

#define RCC_APB1ENR_USART2EN (1UL << 17U)
#define RCC_APB1ENR_CANEN    (1UL << 25U)

/* GPIO BSRR bits */
#define GPIO_BSRR_BS_10     (1UL << 10U)
#define GPIO_BSRR_BS_11     (1UL << 11U)
#define GPIO_BSRR_BS_12     (1UL << 12U)
#define GPIO_BSRR_BR_10     (1UL << 26U)
#define GPIO_BSRR_BR_11     (1UL << 27U)
#define GPIO_BSRR_BR_12     (1UL << 28U)

/* TIM1 bits */
#define TIM_CR1_CEN         (1UL << 0U)
#define TIM_CR1_ARPE        (1UL << 7U)
#define TIM_EGR_UG          (1UL << 0U)
#define TIM_SR_BIF          (1UL << 7U)
#define TIM_CCMR1_OC1PE     (1UL << 3U)
#define TIM_CCMR1_OC1M_Pos  4U
#define TIM_CCMR1_OC2PE     (1UL << 11U)
#define TIM_CCMR1_OC2M_Pos  12U
#define TIM_CCMR2_OC3PE     (1UL << 3U)
#define TIM_CCMR2_OC3M_Pos  4U
#define TIM_CCER_CC1E       (1UL << 0U)
#define TIM_CCER_CC2E       (1UL << 4U)
#define TIM_CCER_CC3E       (1UL << 8U)
#define TIM_BDTR_BKE        (1UL << 12U)
#define TIM_BDTR_AOE        (1UL << 14U)
#define TIM_BDTR_MOE        (1UL << 15U)

/* DMA bits */
#define DMA_CCR_EN          (1UL << 0U)
#define DMA_CCR_PSIZE_0     (1UL << 8U)
#define DMA_CCR_MSIZE_0     (1UL << 10U)
#define DMA_CCR_MINC        (1UL << 7U)
#define DMA_CCR_CIRC        (1UL << 5U)

/* ADC1 bits */
#define ADC_CCR_CKMODE      (3UL << 16U)
#define ADC_CCR_CKMODE_0    (1UL << 16U)
#define ADC_CR_ADEN         (1UL << 0U)
#define ADC_CR_ADSTART      (1UL << 2U)
#define ADC_CR_ADCAL        (1UL << 31U)
#define ADC_CR_ADCALDIF     (1UL << 30U)
#define ADC_CR_ADVREGEN     (3UL << 28U)
#define ADC_CR_ADVREGEN_0   (1UL << 28U)
#define ADC_ISR_ADRDY       (1UL << 0U)
#define ADC_CFGR_DMAEN      (1UL << 0U)
#define ADC_CFGR_DMACFG     (1UL << 1U)
#define ADC_CFGR_CONT       (1UL << 13U)
#define ADC_SQR1_L_Pos      0U
#define ADC_SQR1_SQ1_Pos    6U
#define ADC_SQR1_SQ2_Pos    12U
#define ADC_SQR1_SQ3_Pos    18U
#define ADC_SQR1_SQ4_Pos    24U
#define ADC_SQR2_SQ5_Pos    0U
#define ADC_SQR2_SQ6_Pos    6U
#define ADC_SMPR1_SMP1_Pos  3U
#define ADC_SMPR1_SMP2_Pos  6U
#define ADC_SMPR1_SMP9_Pos  27U
#define ADC_SMPR2_SMP11_Pos 3U
#define ADC_SMPR2_SMP12_Pos 6U
#define ADC_SMPR2_SMP15_Pos 15U

/* USART bits */
#define USART_CR1_UE        (1UL << 0U)
#define USART_CR1_RE        (1UL << 2U)
#define USART_CR1_TE        (1UL << 3U)
#define USART_CR1_RXNEIE    (1UL << 5U)
#define USART_CR1_TXEIE     (1UL << 7U)
#define USART_ISR_RXNE      (1UL << 5U)
#define USART_ISR_TXE       (1UL << 7U)
#define USART_ISR_ORE       (1UL << 3U)
#define USART_ICR_NECF      (1UL << 2U)
#define USART_ICR_FECF      (1UL << 1U)
#define USART_ICR_ORECF     (1UL << 3U)

#define USART1_CR1_UE       USART_CR1_UE
#define USART1_CR1_RE       USART_CR1_RE
#define USART1_CR1_TE       USART_CR1_TE
#define USART1_CR1_RXNEIE   USART_CR1_RXNEIE
#define USART1_CR1_TXEIE    USART_CR1_TXEIE
#define USART1_ISR_RXNE     USART_ISR_RXNE
#define USART1_ISR_TXE      USART_ISR_TXE
#define USART1_ISR_ORE      USART_ISR_ORE
#define USART1_ICR_NECF     USART_ICR_NECF
#define USART1_ICR_FECF     USART_ICR_FECF
#define USART1_ICR_ORECF    USART_ICR_ORECF

#define USART2_CR1_UE       USART_CR1_UE
#define USART2_CR1_RE       USART_CR1_RE
#define USART2_CR1_TE       USART_CR1_TE
#define USART2_CR1_RXNEIE   USART_CR1_RXNEIE
#define USART2_CR1_TXEIE    USART_CR1_TXEIE
#define USART2_ISR_RXNE     USART_ISR_RXNE
#define USART2_ISR_TXE      USART_ISR_TXE
#define USART2_ISR_ORE      USART_ISR_ORE
#define USART2_ICR_NECF     USART_ICR_NECF
#define USART2_ICR_FECF     USART_ICR_FECF
#define USART2_ICR_ORECF    USART_ICR_ORECF

/* bxCAN bits */
#define CAN_MCR_INRQ        (1UL << 0U)
#define CAN_MCR_SLEEP       (1UL << 1U)
#define CAN_MCR_ABOM        (1UL << 6U)
#define CAN_MCR_LBKM        (1UL << 30U)
#define CAN_MCR_SILM        (1UL << 31U)
#define CAN_MSR_INAK        (1UL << 0U)
#define CAN_BTR_TS1_Pos     16U
#define CAN_BTR_TS2_Pos     20U
#define CAN_BTR_SJW_Pos     24U
#define CAN_BTR_BRP_Pos     0U
#define CAN_FMR_FINIT       (1UL << 0U)
#define CAN_FM1R_FBM0       (1UL << 0U)
#define CAN_FS1R_FSC0       (1UL << 0U)
#define CAN_FFA1R_FFA0      (1UL << 0U)
#define CAN_FA1R_FACT0      (1UL << 0U)
#define CAN_TSR_TME0        (1UL << 26U)
#define CAN_TSR_TME1        (1UL << 27U)
#define CAN_TSR_TME2        (1UL << 28U)
#define CAN_RF0R_FMP0       (3UL << 0U)
#define CAN_RF0R_RFOM0      (1UL << 5U)
#define CAN_TI0R_TXRQ       (1UL << 0U)
#define CAN_TI0R_STID_Pos   21U
#define CAN_RI0R_STID_Pos   21U
#define CAN_RDT0R_DLC       (0xFUL << 0U)

#endif /* STM32F302X8_H_ */
