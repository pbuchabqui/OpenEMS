#pragma once
/**
 * @file hal/stm32h562/regs.h
 * @brief Definições de registradores do STM32H562RGT6 (ARM Cortex-M33 @ 250 MHz)
 *
 * Cobertura: RCC, GPIO, TIM2/TIM3/TIM4/TIM5/TIM6/TIM8, ADC1/ADC2, GPDMA1,
 *            FDCAN1, USART1, IWDG, SysTick (via CMSIS), Flash OPTCR/SR, NVIC helpers.
 *
 * Todos os endereços baseados em:
 *   RM0481 — STM32H523/33xx, STM32H562/63xx e STM32H573xx Reference Manual Rev 4
 */

#include <cstdint>

// ─── Macro de acesso a registrador ────────────────────────────────────────────
#define STM32_REG32(addr)  (*reinterpret_cast<volatile uint32_t*>(addr))
#define STM32_REG16(addr)  (*reinterpret_cast<volatile uint16_t*>(addr))

// ─── Bases dos periféricos (RM0481 §3.3, Memory Map) ─────────────────────────
// AHB1
#define GPIOA_BASE   0x42020000UL
#define GPIOB_BASE   0x42020400UL
#define GPIOC_BASE   0x42020800UL
#define GPIOD_BASE   0x42020C00UL
#define GPIOE_BASE   0x42021000UL

// APB1/APB2 timers
#define TIM2_BASE    0x40000000UL
#define TIM3_BASE    0x40000400UL
#define TIM4_BASE    0x40000800UL
#define TIM5_BASE    0x40000C00UL
#define TIM6_BASE    0x40001000UL
#define TIM1_BASE    0x40012C00UL
#define TIM8_BASE    0x40013400UL
#define USART1_BASE  0x40013800UL
#define USART2_BASE  0x40004400UL

// AHB2 — ADC (CMSIS verified: AHB2PERIPH 0x42020000 + 0x8000/0x8100/0x8300)
// Os endereços antigos (0x42022400...) caíam em região sem periférico → acesso
// travava o barramento AHB para sempre (sem fault) até o IWDG resetar.
#define ADC1_BASE    0x42028000UL
#define ADC2_BASE    0x42028100UL
#define ADC12_COMMON 0x42028300UL

// APB1 — FDCAN
#define FDCAN1_BASE  0x4000A400UL
#define FDCAN_SRAM   0x4000AC00UL   // Message RAM

// AHB1 — GPDMA
#define GPDMA1_BASE  0x40020000UL

// APB1 — IWDG
#define IWDG_BASE    0x40003000UL

// PWR (AHB3, offset 0x800 from AHB3PERIPH_BASE_NS=0x44020000)
// Confirmed addresses from stm32h562xx.h PWR_TypeDef struct
#define PWR_BASE     0x44020800UL
#define PWR_VOSCR    STM32_REG32(PWR_BASE + 0x10UL)  // Voltage Scaling Control Register
#define PWR_VOSSR    STM32_REG32(PWR_BASE + 0x14UL)  // Voltage Scaling Status Register
#define PWR_USBSCR   STM32_REG32(PWR_BASE + 0x38UL)  // USB Supply Control Register
#define PWR_VMSR     STM32_REG32(PWR_BASE + 0x3CUL)  // Voltage Monitoring Status Register
// PWR_VOSCR VOS[5:4] bits: 11b=VOS0 (up to 250 MHz), reset=VOS3 (00b, up to ~100 MHz only)
#define PWR_VOSCR_VOS_MSK    (3u << 4u)
#define PWR_VOSCR_VOS0       (3u << 4u)  // 11b: Scale 0, max HCLK 250 MHz
#define PWR_VOSSR_VOSRDY     (1u << 3u)  // Voltage scaling ready flag
#define PWR_VOSSR_ACTVOSRDY  (1u << 13u) // VOS aplicado e pronto (CMSIS pos 13)
#define PWR_VOSSR_ACTVOS_MSK (3u << 14u) // VOS efetivamente em uso (CMSIS pos 14)
#define PWR_VOSSR_ACTVOS_VOS0 (3u << 14u)
// PWR_USBSCR bits (confirmed from stm32h562xx.h)
#define PWR_USBSCR_USB33DEN  (1u << 24u)  // VDDUSB voltage detector enable
#define PWR_USBSCR_USB33SV   (1u << 25u)  // VDDUSB 3.3V supply enable (required for USB PHY)
#define PWR_VMSR_USB33RDY    (1u << 24u)  // VDDUSB 3.3V ready flag

// RCC
#define RCC_BASE     0x44020C00UL

// Flash
#define FLASH_BASE   0x40022000UL

// ─── RCC (Reset and Clock Control) ───────────────────────────────────────────
#define RCC_CR          STM32_REG32(RCC_BASE + 0x000)
#define RCC_CFGR1       STM32_REG32(RCC_BASE + 0x01C)
#define RCC_CFGR2       STM32_REG32(RCC_BASE + 0x020)
#define RCC_PLL1CFGR    STM32_REG32(RCC_BASE + 0x028)
#define RCC_CCIPR1      STM32_REG32(RCC_BASE + 0x0D8)  // USART1SEL[2:0]: 000=PCLK2, 011=hsi_ker_ck
#define RCC_CCIPR5      STM32_REG32(RCC_BASE + 0x0E8)
// FDCANSEL[9:8] (stm32h562xx.h / stm32h5xx_hal_rcc_ex.h): 00=HSE (reset), 01=PLL1Q, 10=PLL2Q
#define RCC_CCIPR5_FDCANSEL_MSK      (3u << 8)
#define RCC_CCIPR5_FDCANSEL_PLL1Q    (1u << 8)
#define RCC_PLL1DIVR    STM32_REG32(RCC_BASE + 0x034)
#define RCC_AHB1ENR     STM32_REG32(RCC_BASE + 0x088)  // AHB1ENR offset 0x88 (CMSIS verified; 0xE8 é o CCIPR5!)
#define RCC_AHB2ENR1    STM32_REG32(RCC_BASE + 0x08C)  // AHB2ENR offset 0x8C (CMSIS verified)
#define RCC_RSR         STM32_REG32(RCC_BASE + 0x0F4)  // Reset status (stm32h562xx.h: RSR offset 0xF4)
#define RCC_RSR_RMVF    (1u << 23)                      // escrever 1 limpa as flags de reset
#define RCC_RSR_BORRSTF (1u << 27)                      // set em power-on e em brown-out
#define RCC_APB1LENR    STM32_REG32(RCC_BASE + 0x09C)  // APB1LENR offset 0x9C (CMSIS verified; 0xF4 é o RSR!)
#define RCC_APB2ENR     STM32_REG32(RCC_BASE + 0x0A4)  // APB2ENR offset 0xA4 (CMSIS verified)

// RCC_CR bits
#define RCC_CR_HSEON    (1u << 16)
#define RCC_CR_HSERDY   (1u << 17)
#define RCC_CR_PLL1ON   (1u << 24)
#define RCC_CR_PLL1RDY  (1u << 25)

// RCC_CFGR1 bits (SW[2:0] / SWS[2:0])
#define RCC_CFGR1_SW_PLL1  (3u << 0)
#define RCC_CFGR1_SWS_PLL1 (3u << 3)

// Clock enables
// ─── GTZC (TrustZone controller — RM0481 §11) ──────────────────────────────
#define GTZC1_BASE              0x40032400UL
#define GTZC1_TZSC_SECCFGR1     STM32_REG32(GTZC1_BASE + 0x10UL)
#define GTZC1_TZSC_SECCFGR2     STM32_REG32(GTZC1_BASE + 0x14UL)
#define GTZC1_TZSC_SECCFGR3     STM32_REG32(GTZC1_BASE + 0x18UL)
#define GTZC1_MPCBB1_CR         STM32_REG32(0x40032C00UL)
#define GTZC1_MPCBB2_CR         STM32_REG32(0x40033000UL)
#define GTZC1_MPCBB3_CR         STM32_REG32(0x40033400UL)

#define RCC_AHB2ENR1_GPIOAEN  (1u << 0)
#define RCC_AHB2ENR1_GPIOBEN  (1u << 1)
#define RCC_AHB2ENR1_GPIOCEN  (1u << 2)
#define RCC_AHB2ENR1_GPIODEN  (1u << 3)
#define RCC_AHB2ENR1_GPIOEEN  (1u << 4)
#define RCC_AHB1ENR_GPDMA1EN  (1u << 0)
// ADC no H562 fica no AHB2 (RCC_AHB2ENR_ADCEN bit 10, CMSIS verified) — o define
// antigo RCC_AHB1ENR_ADC12EN (bit 5 do AHB1ENR) não habilitava clock nenhum do ADC.
#define RCC_AHB2ENR1_ADCEN    (1u << 10)
#define RCC_APB1LENR_TIM2EN   (1u << 0)
#define RCC_APB1LENR_TIM3EN   (1u << 1)
#define RCC_APB1LENR_TIM4EN   (1u << 2)
#define RCC_APB1LENR_TIM5EN   (1u << 3)
#define RCC_APB1LENR_TIM6EN   (1u << 4)
#define RCC_APB1LENR_FDCAN1EN (1u << 9)
#define RCC_APB1LENR_IWDGEN   (1u << 12)
#define RCC_APB1LENR_USART2EN (1u << 17)
#define RCC_APB1LENR_CRSEN    (1u << 24u)  // CRS clock enable (APB1, bit 24)
#define RCC_APB2ENR_TIM1EN    (1u << 11)
#define RCC_APB2ENR_TIM8EN    (1u << 13)
#define RCC_APB2ENR_USART1EN  (1u << 14)

// ─── GPIO (RM0481 §17) ────────────────────────────────────────────────────────
// Offsets comuns a GPIOA..GPIOE
#define GPIO_MODER_OFF   0x00UL
#define GPIO_OTYPER_OFF  0x04UL
#define GPIO_OSPEEDR_OFF 0x08UL
#define GPIO_PUPDR_OFF   0x0CUL
#define GPIO_IDR_OFF     0x10UL
#define GPIO_ODR_OFF     0x14UL
#define GPIO_BSRR_OFF    0x18UL
#define GPIO_AFRL_OFF    0x20UL
#define GPIO_AFRH_OFF    0x24UL

#define GPIOA_MODER   STM32_REG32(GPIOA_BASE + GPIO_MODER_OFF)
#define GPIOA_OTYPER  STM32_REG32(GPIOA_BASE + GPIO_OTYPER_OFF)
#define GPIOA_OSPEEDR STM32_REG32(GPIOA_BASE + GPIO_OSPEEDR_OFF)
#define GPIOA_AFRL    STM32_REG32(GPIOA_BASE + GPIO_AFRL_OFF)
#define GPIOA_AFRH    STM32_REG32(GPIOA_BASE + GPIO_AFRH_OFF)
#define GPIOA_PUPDR   STM32_REG32(GPIOA_BASE + GPIO_PUPDR_OFF)
#define GPIOA_IDR     STM32_REG32(GPIOA_BASE + GPIO_IDR_OFF)
#define GPIOA_BSRR    STM32_REG32(GPIOA_BASE + GPIO_BSRR_OFF)

#define GPIOB_MODER   STM32_REG32(GPIOB_BASE + GPIO_MODER_OFF)
#define GPIOB_OTYPER  STM32_REG32(GPIOB_BASE + GPIO_OTYPER_OFF)
#define GPIOB_ODR     STM32_REG32(GPIOB_BASE + GPIO_ODR_OFF)
#define GPIOB_OSPEEDR STM32_REG32(GPIOB_BASE + GPIO_OSPEEDR_OFF)
#define GPIOB_AFRL    STM32_REG32(GPIOB_BASE + GPIO_AFRL_OFF)
#define GPIOB_AFRH    STM32_REG32(GPIOB_BASE + GPIO_AFRH_OFF)
#define GPIOB_PUPDR   STM32_REG32(GPIOB_BASE + GPIO_PUPDR_OFF)
#define GPIOB_BSRR    STM32_REG32(GPIOB_BASE + GPIO_BSRR_OFF)

#define GPIOC_MODER   STM32_REG32(GPIOC_BASE + GPIO_MODER_OFF)
#define GPIOC_OTYPER  STM32_REG32(GPIOC_BASE + GPIO_OTYPER_OFF)
#define GPIOC_OSPEEDR STM32_REG32(GPIOC_BASE + GPIO_OSPEEDR_OFF)
#define GPIOC_AFRL    STM32_REG32(GPIOC_BASE + GPIO_AFRL_OFF)
#define GPIOC_AFRH    STM32_REG32(GPIOC_BASE + GPIO_AFRH_OFF)
#define GPIOC_PUPDR   STM32_REG32(GPIOC_BASE + GPIO_PUPDR_OFF)
#define GPIOC_BSRR    STM32_REG32(GPIOC_BASE + GPIO_BSRR_OFF)

#define GPIOD_MODER   STM32_REG32(GPIOD_BASE + GPIO_MODER_OFF)
#define GPIOD_OSPEEDR STM32_REG32(GPIOD_BASE + GPIO_OSPEEDR_OFF)
#define GPIOD_AFRL    STM32_REG32(GPIOD_BASE + GPIO_AFRL_OFF)
#define GPIOD_AFRH    STM32_REG32(GPIOD_BASE + GPIO_AFRH_OFF)
#define GPIOD_PUPDR   STM32_REG32(GPIOD_BASE + GPIO_PUPDR_OFF)
#define GPIOD_BSRR    STM32_REG32(GPIOD_BASE + GPIO_BSRR_OFF)

#define GPIOE_MODER   STM32_REG32(GPIOE_BASE + GPIO_MODER_OFF)
#define GPIOE_OTYPER  STM32_REG32(GPIOE_BASE + GPIO_OTYPER_OFF)
#define GPIOE_OSPEEDR STM32_REG32(GPIOE_BASE + GPIO_OSPEEDR_OFF)
#define GPIOE_PUPDR   STM32_REG32(GPIOE_BASE + GPIO_PUPDR_OFF)
#define GPIOE_AFRL    STM32_REG32(GPIOE_BASE + GPIO_AFRL_OFF)
#define GPIOE_AFRH    STM32_REG32(GPIOE_BASE + GPIO_AFRH_OFF)
#define GPIOE_BSRR    STM32_REG32(GPIOE_BASE + GPIO_BSRR_OFF)
#define GPIOE_ODR     STM32_REG32(GPIOE_BASE + GPIO_ODR_OFF)

// GPIO MODER values (2 bits por pino)
#define GPIO_MODER_INPUT  0x0u
#define GPIO_MODER_OUTPUT 0x1u
#define GPIO_MODER_AF     0x2u
#define GPIO_MODER_ANALOG 0x3u

// GPIO OSPEEDR values
#define GPIO_OSPEED_LOW    0x0u
#define GPIO_OSPEED_MEDIUM 0x1u
#define GPIO_OSPEED_HIGH   0x2u
#define GPIO_OSPEED_VHIGH  0x3u

// Alternate Functions relevantes:
//   AF1  = TIM1/TIM2          AF2  = TIM3/TIM4/TIM5
//   AF7  = USART1/USART2/USART3
//   AF9  = FDCAN1/FDCAN2
#define GPIO_AF1   1u
#define GPIO_AF2   2u
#define GPIO_AF3   3u
#define GPIO_AF4   4u
#define GPIO_AF5   5u
#define GPIO_AF7   7u
#define GPIO_AF9   9u
#define GPIO_AF12  12u

// Inline: configura pino como AF
static inline void gpio_set_af(volatile uint32_t* moder,
                                volatile uint32_t* afr_l,
                                volatile uint32_t* afr_h,
                                volatile uint32_t* ospeedr,
                                uint8_t pin, uint8_t af) noexcept {
    // Ordem segura: AFR e OSPEEDR ANTES do MODER. Com MODER=AF primeiro, o pino ficava um
    // instante no AF0 (o reset do AFR) e podia gerar um pulso espúrio nos PWMs.
    // OSPEEDR = very high
    *ospeedr = (*ospeedr & ~(3u << (pin * 2u))) | (GPIO_OSPEED_VHIGH << (pin * 2u));
    // AFR
    if (pin < 8u) {
        *afr_l = (*afr_l & ~(0xFu << (pin * 4u))) | (static_cast<uint32_t>(af) << (pin * 4u));
    } else {
        uint8_t p = pin - 8u;
        *afr_h = (*afr_h & ~(0xFu << (p * 4u))) | (static_cast<uint32_t>(af) << (p * 4u));
    }
    // MODER = AF (10b)
    *moder = (*moder & ~(3u << (pin * 2u))) | (GPIO_MODER_AF << (pin * 2u));
}

// Inline: configura pino como ANALOG (ADC)
static inline void gpio_set_analog(volatile uint32_t* moder, uint8_t pin) noexcept {
    *moder = (*moder & ~(3u << (pin * 2u))) | (GPIO_MODER_ANALOG << (pin * 2u));
}

// ─── TIM genérico (offsets, RM0481 §33) ──────────────────────────────────────
#define TIM_CR1_OFF   0x00UL   // Control register 1
#define TIM_CR2_OFF   0x04UL   // Control register 2
#define TIM_SMCR_OFF  0x08UL   // Slave mode control
#define TIM_DIER_OFF  0x0CUL   // DMA/interrupt enable
#define TIM_SR_OFF    0x10UL   // Status register
#define TIM_EGR_OFF   0x14UL   // Event generation
#define TIM_CCMR1_OFF 0x18UL   // Capture/compare mode 1
#define TIM_CCMR2_OFF 0x1CUL   // Capture/compare mode 2
#define TIM_CCER_OFF  0x20UL   // Capture/compare enable
#define TIM_CNT_OFF   0x24UL   // Counter
#define TIM_PSC_OFF   0x28UL   // Prescaler
#define TIM_ARR_OFF   0x2CUL   // Auto-reload
#define TIM_RCR_OFF   0x30UL   // Repetition counter (advanced timers TIM1/TIM8)
#define TIM_CCR1_OFF  0x34UL   // Capture/compare 1
#define TIM_CCR2_OFF  0x38UL   // Capture/compare 2
#define TIM_CCR3_OFF  0x3CUL   // Capture/compare 3
#define TIM_CCR4_OFF  0x40UL   // Capture/compare 4
#define TIM_BDTR_OFF  0x44UL   // Break and dead-time (TIM1 only)
#define TIM_CR2_MMS_UPDATE (2u << 4)   // MMS = 010 → Update event → TRGO

// TIM_CR1 bits
#define TIM_CR1_CEN   (1u << 0)   // Counter enable
#define TIM_CR1_UDIS  (1u << 1)   // Update disable
#define TIM_CR1_URS   (1u << 2)   // Update request source
#define TIM_CR1_OPM   (1u << 3)   // One-pulse mode
#define TIM_CR1_ARPE  (1u << 7)   // Auto-reload preload enable

// TIM_EGR bits
#define TIM_EGR_UG    (1u << 0)   // Update generation

// TIM_BDTR bits (advanced timers TIM1/TIM8)
#define TIM_BDTR_MOE  (1u << 15)  // Main output enable

// TIM_SR bits
#define TIM_SR_UIF    (1u << 0)   // Update interrupt flag
#define TIM_SR_CC1IF  (1u << 1)   // Capture/compare 1
#define TIM_SR_CC2IF  (1u << 2)   // Capture/compare 2
#define TIM_SR_CC3IF  (1u << 3)   // Capture/compare 3
#define TIM_SR_CC4IF  (1u << 4)   // Capture/compare 4
#define TIM_SR_CC1OF  (1u << 9)   // Overcapture 1

// TIM_DIER bits
#define TIM_DIER_UIE  (1u << 0)
#define TIM_DIER_CC1IE (1u << 1)
#define TIM_DIER_CC2IE (1u << 2)
#define TIM_DIER_CC3IE (1u << 3)
#define TIM_DIER_CC4IE (1u << 4)

// TIM_CCMR1 — Capture/Compare Mode (CH1 e CH2)
// Input Capture
#define TIM_CCMR1_CC1S_TI1  (1u << 0)   // CH1 → IC, mapeado em TI1
#define TIM_CCMR1_CC2S_TI2  (1u << 8)   // CH2 → IC, mapeado em TI2
#define TIM_CCMR1_IC1F_NONE (0u << 4)   // sem filtro
#define TIM_CCMR1_IC2F_NONE (0u << 12)
// Filtro de entrada N=8 amostras @ fDTS/8. Com CKD=00, fDTS=fCK_INT=250 MHz
// (contador a 62.5 MHz via PSC=3), fSAMPLING=31.25 MHz → janela de rejeição
// = 8 × 32 ns ≈ 256 ns. Rejeita glitches EMC abaixo do piso software (800 ns,
// kMinToothTicks) directamente no HW, antes da captura. Jitter de quantização
// ≤32 ns (« orçamento 0,4 µs); latência constante não afecta período/ângulo.
#define TIM_CCMR1_IC1F_N8_DTS8 (9u << 4)   // 0b1001
#define TIM_CCMR1_IC2F_N8_DTS8 (9u << 12)
// Output Compare
#define TIM_CCMR1_OC1M_FROZEN  (0u << 4)
#define TIM_CCMR1_OC1M_ACTIVE  (1u << 4)
#define TIM_CCMR1_OC1M_INACTIVE (2u << 4)
#define TIM_CCMR1_OC1M_FORCE_INACTIVE (4u << 4)
#define TIM_CCMR1_OC1M_FORCE_ACTIVE (5u << 4)
#define TIM_CCMR1_OC1M_PWM1    (6u << 4)
#define TIM_CCMR1_OC2M_FROZEN  (0u << 12)
#define TIM_CCMR1_OC2M_ACTIVE  (1u << 12)
#define TIM_CCMR1_OC2M_INACTIVE (2u << 12)
#define TIM_CCMR1_OC2M_FORCE_INACTIVE (4u << 12)
#define TIM_CCMR1_OC2M_FORCE_ACTIVE (5u << 12)
#define TIM_CCMR1_OC2M_PWM1    (6u << 12)
#define TIM_CCMR1_OC1PE        (1u << 3)   // preload enable CH1
#define TIM_CCMR1_OC2PE        (1u << 11)

// TIM_CCMR2 — CH3 e CH4
#define TIM_CCMR2_OC3M_ACTIVE (1u << 4)
#define TIM_CCMR2_OC3M_INACTIVE (2u << 4)
#define TIM_CCMR2_OC3M_FORCE_INACTIVE (4u << 4)
#define TIM_CCMR2_OC3M_FORCE_ACTIVE (5u << 4)
#define TIM_CCMR2_OC3M_PWM1   (6u << 4)
#define TIM_CCMR2_OC4M_ACTIVE (1u << 12)
#define TIM_CCMR2_OC4M_INACTIVE (2u << 12)
#define TIM_CCMR2_OC4M_FORCE_INACTIVE (4u << 12)
#define TIM_CCMR2_OC4M_FORCE_ACTIVE (5u << 12)
#define TIM_CCMR2_OC4M_PWM1   (6u << 12)
#define TIM_CCMR2_OC3PE       (1u << 3)
#define TIM_CCMR2_OC4PE       (1u << 11)

// TIM_CCER bits (enable + polarity per channel)
#define TIM_CCER_CC1E   (1u << 0)
#define TIM_CCER_CC1P   (1u << 1)   // polarity (0=active high, 1=active low)
#define TIM_CCER_CC1NE  (1u << 2)   // complementary output enable CH1N (advanced timers)
#define TIM_CCER_CC1NP  (1u << 3)   // input capture: 0=rising, 1=falling, 11=both
#define TIM_CCER_CC2E   (1u << 4)
#define TIM_CCER_CC2P   (1u << 5)
#define TIM_CCER_CC3E   (1u << 8)
#define TIM_CCER_CC4E   (1u << 12)


// TIM1 — advanced timer (ignition output compare on LQFP100)
#define TIM1_CR1   STM32_REG32(TIM1_BASE + TIM_CR1_OFF)
#define TIM1_DIER  STM32_REG32(TIM1_BASE + TIM_DIER_OFF)
#define TIM1_SR    STM32_REG32(TIM1_BASE + TIM_SR_OFF)
#define TIM1_EGR   STM32_REG32(TIM1_BASE + TIM_EGR_OFF)
#define TIM1_CCMR1 STM32_REG32(TIM1_BASE + TIM_CCMR1_OFF)
#define TIM1_CCMR2 STM32_REG32(TIM1_BASE + TIM_CCMR2_OFF)
#define TIM1_CCER  STM32_REG32(TIM1_BASE + TIM_CCER_OFF)
#define TIM1_CNT   STM32_REG32(TIM1_BASE + TIM_CNT_OFF)
#define TIM1_PSC   STM32_REG32(TIM1_BASE + TIM_PSC_OFF)
#define TIM1_ARR   STM32_REG32(TIM1_BASE + TIM_ARR_OFF)
#define TIM1_RCR   STM32_REG32(TIM1_BASE + TIM_RCR_OFF)
#define TIM1_CCR1  STM32_REG32(TIM1_BASE + TIM_CCR1_OFF)
#define TIM1_CCR2  STM32_REG32(TIM1_BASE + TIM_CCR2_OFF)
#define TIM1_CCR3  STM32_REG32(TIM1_BASE + TIM_CCR3_OFF)
#define TIM1_CCR4  STM32_REG32(TIM1_BASE + TIM_CCR4_OFF)
#define TIM1_BDTR  STM32_REG32(TIM1_BASE + TIM_BDTR_OFF)

// TIM2 — 32-bit timer (master timebase / flex fuel, not yet used)
#define TIM2_CR1   STM32_REG32(TIM2_BASE + TIM_CR1_OFF)
#define TIM2_DIER  STM32_REG32(TIM2_BASE + TIM_DIER_OFF)
#define TIM2_SR    STM32_REG32(TIM2_BASE + TIM_SR_OFF)
#define TIM2_EGR   STM32_REG32(TIM2_BASE + TIM_EGR_OFF)
#define TIM2_CCMR1 STM32_REG32(TIM2_BASE + TIM_CCMR1_OFF)
#define TIM2_CCMR2 STM32_REG32(TIM2_BASE + TIM_CCMR2_OFF)
#define TIM2_CCER  STM32_REG32(TIM2_BASE + TIM_CCER_OFF)
#define TIM2_CNT   STM32_REG32(TIM2_BASE + TIM_CNT_OFF)
#define TIM2_PSC   STM32_REG32(TIM2_BASE + TIM_PSC_OFF)
#define TIM2_ARR   STM32_REG32(TIM2_BASE + TIM_ARR_OFF)
#define TIM2_CCR1  STM32_REG32(TIM2_BASE + TIM_CCR1_OFF)
#define TIM2_CCR2  STM32_REG32(TIM2_BASE + TIM_CCR2_OFF)
#define TIM2_CCR3  STM32_REG32(TIM2_BASE + TIM_CCR3_OFF)
#define TIM2_CCR4  STM32_REG32(TIM2_BASE + TIM_CCR4_OFF)

// TIM5 — 32-bit free-running counter (CKP input capture)
#define TIM5_CR1   STM32_REG32(TIM5_BASE + TIM_CR1_OFF)
#define TIM5_DIER  STM32_REG32(TIM5_BASE + TIM_DIER_OFF)
#define TIM5_SR    STM32_REG32(TIM5_BASE + TIM_SR_OFF)
#define TIM5_CCMR1 STM32_REG32(TIM5_BASE + TIM_CCMR1_OFF)
#define TIM5_CCER  STM32_REG32(TIM5_BASE + TIM_CCER_OFF)
#define TIM5_CNT   STM32_REG32(TIM5_BASE + TIM_CNT_OFF)
#define TIM5_PSC   STM32_REG32(TIM5_BASE + TIM_PSC_OFF)
#define TIM5_ARR   STM32_REG32(TIM5_BASE + TIM_ARR_OFF)
#define TIM5_CCR1  STM32_REG32(TIM5_BASE + TIM_CCR1_OFF)  // CKP timestamp travado
#define TIM5_CCR2  STM32_REG32(TIM5_BASE + TIM_CCR2_OFF)  // CMP timestamp travado
#define TIM5_CCMR2 STM32_REG32(TIM5_BASE + TIM_CCMR2_OFF)
#define TIM5_CCR3  STM32_REG32(TIM5_BASE + TIM_CCR3_OFF)  // Event dispatcher compare
#define TIM5_EGR   STM32_REG32(TIM5_BASE + TIM_EGR_OFF)

// TIM8 — advanced timer (kept for reference; ignition migrated to TIM1 on LQFP100)
#define TIM8_CR1   STM32_REG32(TIM8_BASE + TIM_CR1_OFF)
#define TIM8_DIER  STM32_REG32(TIM8_BASE + TIM_DIER_OFF)
#define TIM8_SR    STM32_REG32(TIM8_BASE + TIM_SR_OFF)
#define TIM8_EGR   STM32_REG32(TIM8_BASE + TIM_EGR_OFF)
#define TIM8_CCMR1 STM32_REG32(TIM8_BASE + TIM_CCMR1_OFF)
#define TIM8_CCMR2 STM32_REG32(TIM8_BASE + TIM_CCMR2_OFF)
#define TIM8_CCER  STM32_REG32(TIM8_BASE + TIM_CCER_OFF)
#define TIM8_CNT   STM32_REG32(TIM8_BASE + TIM_CNT_OFF)
#define TIM8_PSC   STM32_REG32(TIM8_BASE + TIM_PSC_OFF)
#define TIM8_ARR   STM32_REG32(TIM8_BASE + TIM_ARR_OFF)
#define TIM8_CCR1  STM32_REG32(TIM8_BASE + TIM_CCR1_OFF)
#define TIM8_CCR2  STM32_REG32(TIM8_BASE + TIM_CCR2_OFF)
#define TIM8_CCR3  STM32_REG32(TIM8_BASE + TIM_CCR3_OFF)
#define TIM8_CCR4  STM32_REG32(TIM8_BASE + TIM_CCR4_OFF)
#define TIM8_BDTR  STM32_REG32(TIM8_BASE + TIM_BDTR_OFF)

// TIM3 — PWM (Wastegate CH2)
#define TIM3_CR1   STM32_REG32(TIM3_BASE + TIM_CR1_OFF)
#define TIM3_CR2   STM32_REG32(TIM3_BASE + TIM_CR2_OFF)
#define TIM3_SR    STM32_REG32(TIM3_BASE + TIM_SR_OFF)
#define TIM3_CCMR1 STM32_REG32(TIM3_BASE + TIM_CCMR1_OFF)
#define TIM3_CCER  STM32_REG32(TIM3_BASE + TIM_CCER_OFF)
#define TIM3_CNT   STM32_REG32(TIM3_BASE + TIM_CNT_OFF)
#define TIM3_PSC   STM32_REG32(TIM3_BASE + TIM_PSC_OFF)
#define TIM3_ARR   STM32_REG32(TIM3_BASE + TIM_ARR_OFF)
#define TIM3_DIER  STM32_REG32(TIM3_BASE + TIM_DIER_OFF)
#define TIM3_CCMR2 STM32_REG32(TIM3_BASE + TIM_CCMR2_OFF)
#define TIM3_CCR1  STM32_REG32(TIM3_BASE + TIM_CCR1_OFF)
#define TIM3_CCR2  STM32_REG32(TIM3_BASE + TIM_CCR2_OFF)
#define TIM3_CCR3  STM32_REG32(TIM3_BASE + TIM_CCR3_OFF)
#define TIM3_CCR4  STM32_REG32(TIM3_BASE + TIM_CCR4_OFF)
#define TIM3_EGR   STM32_REG32(TIM3_BASE + TIM_EGR_OFF)

// TIM4 — PWM (VVT Exhaust CH1 + VVT Intake CH2)
#define TIM4_CR1   STM32_REG32(TIM4_BASE + TIM_CR1_OFF)
#define TIM4_CR2   STM32_REG32(TIM4_BASE + TIM_CR2_OFF)
#define TIM4_SR    STM32_REG32(TIM4_BASE + TIM_SR_OFF)
#define TIM4_CCMR1 STM32_REG32(TIM4_BASE + TIM_CCMR1_OFF)
#define TIM4_CCER  STM32_REG32(TIM4_BASE + TIM_CCER_OFF)
#define TIM4_CNT   STM32_REG32(TIM4_BASE + TIM_CNT_OFF)
#define TIM4_PSC   STM32_REG32(TIM4_BASE + TIM_PSC_OFF)
#define TIM4_ARR   STM32_REG32(TIM4_BASE + TIM_ARR_OFF)
#define TIM4_CCR1  STM32_REG32(TIM4_BASE + TIM_CCR1_OFF)
#define TIM4_CCR2  STM32_REG32(TIM4_BASE + TIM_CCR2_OFF)
#define TIM4_EGR   STM32_REG32(TIM4_BASE + TIM_EGR_OFF)

// TIM6 — basic timer (ADC TRGO trigger)
#define TIM6_CR1   STM32_REG32(TIM6_BASE + TIM_CR1_OFF)
#define TIM6_CR2   STM32_REG32(TIM6_BASE + TIM_CR2_OFF)
#define TIM6_SR    STM32_REG32(TIM6_BASE + TIM_SR_OFF)
#define TIM6_CNT   STM32_REG32(TIM6_BASE + TIM_CNT_OFF)
#define TIM6_PSC   STM32_REG32(TIM6_BASE + TIM_PSC_OFF)
#define TIM6_ARR   STM32_REG32(TIM6_BASE + TIM_ARR_OFF)
#define TIM6_EGR   STM32_REG32(TIM6_BASE + TIM_EGR_OFF)

// TIM15 — advanced timer (legacy PE5 on VGT6; RGT6 ETB uses TIM3_CH1/PA6)
#define TIM15_BASE   0x40014000UL
#define RCC_APB2ENR_TIM15EN (1u << 16)
#define TIM15_CR1   STM32_REG32(TIM15_BASE + TIM_CR1_OFF)
#define TIM15_EGR   STM32_REG32(TIM15_BASE + TIM_EGR_OFF)
#define TIM15_CCMR1 STM32_REG32(TIM15_BASE + TIM_CCMR1_OFF)
#define TIM15_CCER  STM32_REG32(TIM15_BASE + TIM_CCER_OFF)
#define TIM15_PSC   STM32_REG32(TIM15_BASE + TIM_PSC_OFF)
#define TIM15_ARR   STM32_REG32(TIM15_BASE + TIM_ARR_OFF)
#define TIM15_CCR1  STM32_REG32(TIM15_BASE + TIM_CCR1_OFF)
#define TIM15_BDTR  STM32_REG32(TIM15_BASE + TIM_BDTR_OFF)

// ─── ADC (RM0481 §25) ─────────────────────────────────────────────────────────
#define ADC_ISR_OFF    0x00UL
#define ADC_IER_OFF    0x04UL
#define ADC_CR_OFF     0x08UL
#define ADC_CFGR1_OFF  0x0CUL
#define ADC_CFGR2_OFF  0x10UL
#define ADC_SMPR1_OFF  0x14UL
#define ADC_SMPR2_OFF  0x18UL
#define ADC_SQR1_OFF   0x30UL
#define ADC_DIFSEL_OFF 0xB0UL  // stm32h562xx.h: ADC_TypeDef.DIFSEL
#define ADC_SQR2_OFF   0x34UL
#define ADC_SQR3_OFF   0x38UL
#define ADC_SQR4_OFF   0x3CUL
#define ADC_DR_OFF     0x40UL
#define ADC_OFR1_OFF   0x60UL

// Common registers (ADC1+ADC2 shared)
#define ADC12_CCR_OFF  0x08UL

#define ADC1_ISR   STM32_REG32(ADC1_BASE + ADC_ISR_OFF)
#define ADC1_CR    STM32_REG32(ADC1_BASE + ADC_CR_OFF)
#define ADC1_CFGR1 STM32_REG32(ADC1_BASE + ADC_CFGR1_OFF)
#define ADC1_CFGR2 STM32_REG32(ADC1_BASE + ADC_CFGR2_OFF)
#define ADC1_SMPR1 STM32_REG32(ADC1_BASE + ADC_SMPR1_OFF)
#define ADC1_SMPR2 STM32_REG32(ADC1_BASE + ADC_SMPR2_OFF)
#define ADC1_SQR1  STM32_REG32(ADC1_BASE + ADC_SQR1_OFF)
#define ADC1_SQR2  STM32_REG32(ADC1_BASE + ADC_SQR2_OFF)
#define ADC1_DR    STM32_REG32(ADC1_BASE + ADC_DR_OFF)
#define ADC1_DIFSEL STM32_REG32(ADC1_BASE + ADC_DIFSEL_OFF)

#define ADC2_ISR   STM32_REG32(ADC2_BASE + ADC_ISR_OFF)
#define ADC2_CR    STM32_REG32(ADC2_BASE + ADC_CR_OFF)
#define ADC2_CFGR1 STM32_REG32(ADC2_BASE + ADC_CFGR1_OFF)
#define ADC2_CFGR2 STM32_REG32(ADC2_BASE + ADC_CFGR2_OFF)
#define ADC2_SMPR1 STM32_REG32(ADC2_BASE + ADC_SMPR1_OFF)
#define ADC2_SMPR2 STM32_REG32(ADC2_BASE + ADC_SMPR2_OFF)
#define ADC2_SQR1  STM32_REG32(ADC2_BASE + ADC_SQR1_OFF)
#define ADC2_SQR2  STM32_REG32(ADC2_BASE + ADC_SQR2_OFF)
#define ADC2_DR    STM32_REG32(ADC2_BASE + ADC_DR_OFF)

#define ADC12_CCR  STM32_REG32(ADC12_COMMON + ADC12_CCR_OFF)

// ADC_CR bits
#define ADC_CR_ADEN    (1u << 0)
#define ADC_CR_ADDIS   (1u << 1)
#define ADC_CR_ADSTART (1u << 2)
#define ADC_CR_ADSTP   (1u << 4)
#define ADC_CR_ADCAL   (1u << 31)
#define ADC_CR_ADCALDIF (1u << 30)
#define ADC_CR_DEEPPWD (1u << 29)
#define ADC_CR_ADVREGEN (1u << 28)

// ADC_ISR bits
#define ADC_ISR_ADRDY  (1u << 0)
#define ADC_ISR_EOC    (1u << 2)
#define ADC_ISR_EOS    (1u << 3)

// ADC_IER — interrupt enable register (offset 0x04)
#define ADC_IER_OFF    0x04UL
#define ADC_IER_EOCIE  (1u << 2)   // End of conversion interrupt enable
#define ADC_IER_EOSIE  (1u << 3)   // End of sequence interrupt enable
#define ADC1_IER  STM32_REG32(ADC1_BASE + ADC_IER_OFF)
#define ADC2_IER  STM32_REG32(ADC2_BASE + ADC_IER_OFF)

// ADC_CFGR1 bits
#define ADC_CFGR1_DMAEN (1u << 0)
#define ADC_CFGR1_DMACFG (1u << 1)
#define ADC_CFGR1_RES_12BIT  (0u << 2)
#define ADC_CFGR1_RES_10BIT  (1u << 2)
#define ADC_CFGR1_EXTEN_RISING (1u << 10)
// EXTSEL[4:0] = 0b01101 → TIM6_TRGO (ver RM0481 Tab.125)
#define ADC_CFGR1_EXTSEL_TIM6_TRGO (13u << 5)
#define ADC_CFGR1_OVRMOD (1u << 12)  // 1 = overrun sobrescreve DR (não trava ADSTART)
#define ADC_CFGR1_CONT   (1u << 13)
#define ADC_CFGR1_DISCEN (1u << 16)

// ADC12_CCR bits
#define ADC12_CCR_CKMODE_HCLK_DIV4 (3u << 16)  // CKMODE[1:0] = 11 → adc_hclk/4
#define ADC12_CCR_PRESC_DIV4       (2u << 18)  // Async PRESC /4 (unused with CKMODE != 0)

// ─── GPDMA1 (RM0481 §16) ─────────────────────────────────────────────────────
#define GPDMA_CH_STRIDE 0x80UL
#define GPDMA_CH0_BASE  (GPDMA1_BASE + 0x050UL)
#define GPDMA_CH1_BASE  (GPDMA1_BASE + 0x0D0UL)

#define GPDMA_CLLBAR_OFF 0x00UL
#define GPDMA_CFCR_OFF   0x0CUL
#define GPDMA_CSR_OFF    0x10UL
#define GPDMA_CCR_OFF    0x14UL
#define GPDMA_CTR1_OFF   0x40UL
#define GPDMA_CTR2_OFF   0x44UL
#define GPDMA_CBR1_OFF   0x48UL
#define GPDMA_CSAR_OFF   0x4CUL
#define GPDMA_CDAR_OFF   0x50UL
#define GPDMA_CTR3_OFF   0x54UL
#define GPDMA_CBR2_OFF   0x58UL
#define GPDMA_CLLR_OFF   0x7CUL

#define GPDMA_REG(ch_base, off) STM32_REG32((ch_base) + (off))
#define GPDMA1_CH0_CFCR GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CFCR_OFF)
#define GPDMA1_CH0_CSR  GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CSR_OFF)
#define GPDMA1_CH0_CCR  GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CCR_OFF)
#define GPDMA1_CH0_CTR1 GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CTR1_OFF)
#define GPDMA1_CH0_CTR2 GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CTR2_OFF)
#define GPDMA1_CH0_CBR1 GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CBR1_OFF)
#define GPDMA1_CH0_CSAR GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CSAR_OFF)
#define GPDMA1_CH0_CDAR GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CDAR_OFF)
#define GPDMA1_CH0_CTR3 GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CTR3_OFF)
#define GPDMA1_CH0_CBR2 GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CBR2_OFF)
#define GPDMA1_CH0_CLLR GPDMA_REG(GPDMA_CH0_BASE, GPDMA_CLLR_OFF)

#define GPDMA1_CH1_CFCR GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CFCR_OFF)
#define GPDMA1_CH1_CSR  GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CSR_OFF)
#define GPDMA1_CH1_CCR  GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CCR_OFF)
#define GPDMA1_CH1_CTR1 GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CTR1_OFF)
#define GPDMA1_CH1_CTR2 GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CTR2_OFF)
#define GPDMA1_CH1_CBR1 GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CBR1_OFF)
#define GPDMA1_CH1_CSAR GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CSAR_OFF)
#define GPDMA1_CH1_CDAR GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CDAR_OFF)
#define GPDMA1_CH1_CTR3 GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CTR3_OFF)
#define GPDMA1_CH1_CBR2 GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CBR2_OFF)
#define GPDMA1_CH1_CLLR GPDMA_REG(GPDMA_CH1_BASE, GPDMA_CLLR_OFF)

#define GPDMA_CCR_EN      (1u << 0)
#define GPDMA_CCR_RESET   (1u << 1)
#define GPDMA_CCR_TCIE    (1u << 8)
#define GPDMA_CCR_DTEIE   (1u << 10)
#define GPDMA_CCR_USEIE   (1u << 12)
#define GPDMA_CCR_PRIO_HIGH (2u << 22)
// Continuidade no GPDMA do H5 é via linked-list (LLI em RAM apontada por
// CLLBAR+CLLR), NÃO por um bit circular no CCR. Update bits do CLLR (RM0481/CMSIS):
#define GPDMA_CLLR_LA_MASK 0x0000FFFCu  // LA[15:2] — endereço (low) do próximo LLI
#define GPDMA_CLLR_ULL    (1u << 16)    // recarrega CLLR do LLI
#define GPDMA_CLLR_UDA    (1u << 27)    // recarrega CDAR do LLI
#define GPDMA_CLLR_UB1    (1u << 29)    // recarrega CBR1 do LLI

#define GPDMA_CSR_TCF     (1u << 8)
#define GPDMA_CSR_DTEF    (1u << 10)
#define GPDMA_CSR_USEF    (1u << 12)
#define GPDMA_CFCR_ALL    (GPDMA_CSR_TCF | (1u << 9) | GPDMA_CSR_DTEF | (1u << 11) | GPDMA_CSR_USEF | (1u << 13) | (1u << 14))

#define GPDMA_CTR1_HALFWORD_TO_HALFWORD_INC_DEST \
    ((1u << 0) | (1u << 16) | (1u << 19))
#define GPDMA_CTR2_REQSEL_ADC1 0u
#define GPDMA_CTR2_REQSEL_ADC2 1u
#define GPDMA_CTR2_TCEM_BLOCK  0u

// ─── FDCAN1 (RM0481 §51) ──────────────────────────────────────────────────────
#define FDCAN_CCCR_OFF   0x018UL   // CC Control Register
#define FDCAN_NBTP_OFF   0x01CUL   // Nominal Bit Timing
#define FDCAN_DBTP_OFF   0x00CUL   // Data Bit Timing
#define FDCAN_RXGFC_OFF  0x080UL   // Global Filter Config
#define FDCAN_TXBC_OFF   0x0C0UL   // TX Buffer Config
#define FDCAN_TXFQS_OFF  0x0C4UL   // TX FIFO/Queue Status
// Offsets conferidos com o CMSIS da ST (stm32h563xx.h, FDCAN_GlobalTypeDef). O FDCAN do H5 é
// o mesmo do G4: Message RAM de layout FIXO, sem RXF0C (0x0A0..0x0BC são reservados). Os
// valores antigos (RXF0S 0x0A4, RXF0A 0x0A8, TXBRP 0x0CC, TXBAR 0x0D0) eram os do H7: o RX
// lia um registrador reservado (sempre 0) e o "TXBAR" era na verdade o TXBCR (cancelamento).
#define FDCAN_TXBRP_OFF  0x0C8UL   // TX Buffer Request Pending
#define FDCAN_TXBAR_OFF  0x0CCUL   // TX Buffer Add Request
#define FDCAN_RXF0S_OFF  0x090UL   // RX FIFO0 Status
#define FDCAN_RXF0A_OFF  0x094UL   // RX FIFO0 Acknowledge
#define FDCAN_PSR_OFF    0x044UL   // Protocol Status Register (bit 7 = BO, bus-off)
#define FDCAN_IR_OFF     0x050UL   // Interrupt Register
#define FDCAN_IE_OFF     0x054UL   // Interrupt Enable
#define FDCAN_ILE_OFF    0x05CUL   // Interrupt Line Enable

#define FDCAN1_CCCR  STM32_REG32(FDCAN1_BASE + FDCAN_CCCR_OFF)
#define FDCAN1_NBTP  STM32_REG32(FDCAN1_BASE + FDCAN_NBTP_OFF)
#define FDCAN1_RXGFC STM32_REG32(FDCAN1_BASE + FDCAN_RXGFC_OFF)
#define FDCAN1_TXBC  STM32_REG32(FDCAN1_BASE + FDCAN_TXBC_OFF)
#define FDCAN1_TXFQS STM32_REG32(FDCAN1_BASE + FDCAN_TXFQS_OFF)
#define FDCAN1_TXBRP STM32_REG32(FDCAN1_BASE + FDCAN_TXBRP_OFF)
#define FDCAN1_TXBAR STM32_REG32(FDCAN1_BASE + FDCAN_TXBAR_OFF)
#define FDCAN1_RXF0S STM32_REG32(FDCAN1_BASE + FDCAN_RXF0S_OFF)
#define FDCAN1_RXF0A STM32_REG32(FDCAN1_BASE + FDCAN_RXF0A_OFF)
#define FDCAN1_PSR   STM32_REG32(FDCAN1_BASE + FDCAN_PSR_OFF)
#define FDCAN1_IR    STM32_REG32(FDCAN1_BASE + FDCAN_IR_OFF)
#define FDCAN1_IE    STM32_REG32(FDCAN1_BASE + FDCAN_IE_OFF)

// FDCAN_IR bits (stm32h562xx.h: FDCAN_IR_RF0L_Pos = 2)
#define FDCAN_IR_RF0L    (1u << 2)    // Rx FIFO 0 Message Lost (W1C)

// FDCAN_PSR bits
#define FDCAN_PSR_BO     (1u << 7)    // Bus_Off Status

// FDCAN_CCCR bits
#define FDCAN_CCCR_INIT  (1u << 0)
#define FDCAN_CCCR_CCE   (1u << 1)    // Config Change Enable
#define FDCAN_CCCR_ASM   (1u << 2)    // Restricted Operation Mode
#define FDCAN_CCCR_CSA   (1u << 3)    // Clock Stop Acknowledge
#define FDCAN_CCCR_CSR   (1u << 4)    // Clock Stop Request
#define FDCAN_CCCR_MON   (1u << 5)    // Bus Monitoring Mode
#define FDCAN_CCCR_DAR   (1u << 6)    // Disable Automatic Retransmission
#define FDCAN_CCCR_TEST  (1u << 7)    // Test Mode Enable
#define FDCAN_CCCR_FDOE  (1u << 8)    // FD Operation Enable
#define FDCAN_CCCR_BRSE  (1u << 9)    // Bit Rate Switch Enable

// ─── USART1 / USART2 (RM0481 §49) ────────────────────────────────────────────
#define USART_CR1_OFF  0x00UL
#define USART_CR2_OFF  0x04UL
#define USART_CR3_OFF  0x08UL
#define USART_BRR_OFF  0x0CUL
#define USART_ISR_OFF  0x1CUL
#define USART_ICR_OFF  0x20UL
#define USART_RDR_OFF  0x24UL
#define USART_TDR_OFF  0x28UL

#define USART1_CR1 STM32_REG32(USART1_BASE + USART_CR1_OFF)
#define USART1_CR2 STM32_REG32(USART1_BASE + USART_CR2_OFF)
#define USART1_CR3 STM32_REG32(USART1_BASE + USART_CR3_OFF)
#define USART1_BRR STM32_REG32(USART1_BASE + USART_BRR_OFF)
#define USART1_ISR STM32_REG32(USART1_BASE + USART_ISR_OFF)
#define USART1_ICR STM32_REG32(USART1_BASE + USART_ICR_OFF)
#define USART1_RDR STM32_REG32(USART1_BASE + USART_RDR_OFF)
#define USART1_TDR STM32_REG32(USART1_BASE + USART_TDR_OFF)

// USART2 — registradores (reservado; PA2/PA3 são ADC)
#define USART2_CR1 STM32_REG32(USART2_BASE + USART_CR1_OFF)
#define USART2_CR2 STM32_REG32(USART2_BASE + USART_CR2_OFF)
#define USART2_CR3 STM32_REG32(USART2_BASE + USART_CR3_OFF)
#define USART2_BRR STM32_REG32(USART2_BASE + USART_BRR_OFF)
#define USART2_ISR STM32_REG32(USART2_BASE + USART_ISR_OFF)
#define USART2_ICR STM32_REG32(USART2_BASE + USART_ICR_OFF)
#define USART2_RDR STM32_REG32(USART2_BASE + USART_RDR_OFF)
#define USART2_TDR STM32_REG32(USART2_BASE + USART_TDR_OFF)

// USART3 — nao usado no MVP; PB10/PB11 pertencem a TIM2_CH3/CH4
#define USART3_BASE  0x40004800UL
#define RCC_APB1LENR_USART3EN  (1u << 18)
#define USART3_CR1 STM32_REG32(USART3_BASE + USART_CR1_OFF)
#define USART3_CR2 STM32_REG32(USART3_BASE + USART_CR2_OFF)
#define USART3_CR3 STM32_REG32(USART3_BASE + USART_CR3_OFF)
#define USART3_BRR STM32_REG32(USART3_BASE + USART_BRR_OFF)
#define USART3_ISR STM32_REG32(USART3_BASE + USART_ISR_OFF)
#define USART3_ICR STM32_REG32(USART3_BASE + USART_ICR_OFF)
#define USART3_RDR STM32_REG32(USART3_BASE + USART_RDR_OFF)
#define USART3_TDR STM32_REG32(USART3_BASE + USART_TDR_OFF)

// USART_CR1 bits
#define USART_CR1_UE    (1u << 0)
#define USART_CR1_RE    (1u << 2)
#define USART_CR1_TE    (1u << 3)
#define USART_CR1_FIFOEN (1u << 29)

// USART_ISR bits
#define USART_ISR_PE    (1u << 0)   // Parity error
#define USART_ISR_FE    (1u << 1)   // Framing error
#define USART_ISR_NE    (1u << 2)   // Noise detection flag
#define USART_ISR_ORE   (1u << 3)   // Overrun error
#define USART_ISR_RXNE  (1u << 5)   // RX not empty (data available)
#define USART_ISR_TC    (1u << 6)   // Transmission complete
#define USART_ICR_PECF  (1u << 0)
#define USART_ICR_FECF  (1u << 1)
#define USART_ICR_NECF  (1u << 2)
#define USART_ICR_ORECF (1u << 3)
#define USART_ISR_TXE   (1u << 7)   // TX register empty

// ─── IWDG (Independent Watchdog, RM0481 §35) ─────────────────────────────────
#define IWDG_KR_OFF   0x00UL
#define IWDG_PR_OFF   0x04UL
#define IWDG_RLR_OFF  0x08UL
#define IWDG_SR_OFF   0x0CUL

#define IWDG_KR  STM32_REG32(IWDG_BASE + IWDG_KR_OFF)
#define IWDG_PR  STM32_REG32(IWDG_BASE + IWDG_PR_OFF)
#define IWDG_RLR STM32_REG32(IWDG_BASE + IWDG_RLR_OFF)
#define IWDG_SR  STM32_REG32(IWDG_BASE + IWDG_SR_OFF)
#define IWDG_SR_PVU  (1u << 0u)   // prescaler update in progress
#define IWDG_SR_RVU  (1u << 1u)   // reload value update in progress

#define IWDG_KR_REFRESH  0xAAAAu
#define IWDG_KR_ACCESS   0x5555u
#define IWDG_KR_START    0xCCCCu

// IWDG_PR: prescaler do IWDG (LSI ~32 kHz). /32 → 1000 Hz, /256 → 125 Hz.
#define IWDG_PR_DIV32    0x3u
#define IWDG_PR_DIV256   0x6u    // /256 → 125 Hz @ 32 kHz LSI
#define IWDG_RLR_800MS   99u     // com /256 → 100 ticks a 125 Hz = 0,8 s (runtime do main_stm32.cpp)
#define IWDG_RLR_1S      999u    // com /32 → 1s
#define IWDG_RLR_10S     1249u   // com /256 → 10s (boot completo + margem)

// ─── Flash (RM0481 §7) ───────────────────────────────────────────────────────
// BUG HISTÓRICO (corrigido 2026-07-10): esta HAL assumia um par CR1/CR2,
// SR1/SR2, KEYR1/KEYR2, CCR1/CCR2 com offset +0x100 entre "bank1" e "bank2",
// modelo do STM32H7. O STM32H562 NÃO tem essa separação — verificado contra
// o CMSIS oficial (cmsis-device-h5, stm32h562xx.h): existe um ÚNICO conjunto
// de registos non-secure (NSKEYR@0x04, NSSR@0x20, NSCR@0x28, NSCCR@0x30); o
// banco alvo (Bank1 0x08000000 vs Bank2 0x08080000) escolhe-se pelo bit
// BKSEL em NSCR — só relevante para ERASE (que referencia sector por número,
// 0-63 por banco); PROGRAM usa o endereço mapeado em memória directamente.
// Os offsets antigos (+0x100) caíam em espaço reservado: erase/program
// "sucediam" instantaneamente sem tocar a flash real (SR sempre lia 0 —
// sem BSY, sem erro) — sintoma: burn reporta OK mas não sobrevive a
// power-cycle. Ver stm32h5xx_hal_flash.c/stm32h5xx_hal_flash_ex.c (ST) para
// a sequência de referência.
#define FLASH_ACR_OFF     0x000UL
#define FLASH_NSKEYR_OFF  0x004UL
#define FLASH_OPTKEYR_OFF 0x00CUL
#define FLASH_OPTCR_OFF   0x01CUL
#define FLASH_NSSR_OFF    0x020UL
#define FLASH_NSCR_OFF    0x028UL
#define FLASH_NSCCR_OFF   0x030UL

#define FLASH_ACR    STM32_REG32(FLASH_BASE + FLASH_ACR_OFF)
#define FLASH_NSSR   STM32_REG32(FLASH_BASE + FLASH_NSSR_OFF)
#define FLASH_NSCR   STM32_REG32(FLASH_BASE + FLASH_NSCR_OFF)
#define FLASH_NSCCR  STM32_REG32(FLASH_BASE + FLASH_NSCCR_OFF)
#define FLASH_NSKEYR STM32_REG32(FLASH_BASE + FLASH_NSKEYR_OFF)

// Flash_NSSR bits
#define FLASH_SR_BSY   (1u << 0)
#define FLASH_SR_WBNE  (1u << 1)   // Write buffer not empty
#define FLASH_SR_DBNE  (1u << 3)   // Data buffer not empty
#define FLASH_SR_EOP   (1u << 16)  // End of program
#define FLASH_SR_PGSERR (1u << 18) // Program sequence error
#define FLASH_SR_WRPERR (1u << 17) // Write protection error

// Flash_NSCR bits
#define FLASH_CR_LOCK  (1u << 0)
#define FLASH_CR_PG    (1u << 1)   // Programming enable
#define FLASH_CR_SER   (1u << 2)   // Sector erase
#define FLASH_CR_BER   (1u << 3)   // Bank erase
#define FLASH_CR_STRT  (1u << 5)   // Erase start ("START" no CMSIS)
#define FLASH_CR_SNB_SHIFT 6       // Sector number: 7 bits [12:6] (128 setores totais, 0-63/banco)
#define FLASH_CR_SNB_MASK  (0x7Fu << FLASH_CR_SNB_SHIFT)
#define FLASH_CR_BKSEL (1u << 31)  // 0=Bank1 (0x08000000) 1=Bank2 (0x08080000) — só ERASE

// Flash_ACR: latency / prefetch
// FLASH_ACR no H5 (CMSIS verified): LATENCY[3:0], WRHIGHFREQ[5:4], PRFTEN(8).
// ICEN/DCEN (bits 9/10, herdados de F4/H7) NÃO existem no H5 — removidos.
// WRHIGHFREQ é OBRIGATÓRIO: 0b10 para 150<HCLK≤250MHz; sem ele a flash
// retorna lixo a 250MHz (crash logo após o switch para PLL).
#define FLASH_ACR_LATENCY_5WS    (5u << 0)
#define FLASH_ACR_WRHIGHFREQ_MSK (3u << 4)
#define FLASH_ACR_WRHIGHFREQ_250 (2u << 4)   // 0b10: 150-250 MHz
#define FLASH_ACR_PRFTEN         (1u << 8)

// ICACHE (RM0481 §8). Base NS = AHB1PERIPH_BASE_NS (0x40020000) + 0x10400 (stm32h562xx.h ICACHE_BASE_NS),
// o mesmo domínio NS do FLASH_BASE acima. Desabilitado no reset (EN=0); o reset dispara uma invalidação.
#define ICACHE_BASE      0x40030400UL
#define ICACHE_CR        STM32_REG32(ICACHE_BASE + 0x00UL)
#define ICACHE_SR        STM32_REG32(ICACHE_BASE + 0x04UL)
#define ICACHE_HMONR     STM32_REG32(ICACHE_BASE + 0x10UL)   // hit monitor (32 bit)
#define ICACHE_MMONR     STM32_REG32(ICACHE_BASE + 0x14UL)   // miss monitor (16 bit)
#define ICACHE_CR_EN       (1u << 0)
#define ICACHE_CR_CACHEINV (1u << 1)
#define ICACHE_CR_HITMEN   (1u << 16)
#define ICACHE_CR_MISSMEN  (1u << 17)
#define ICACHE_CR_HITMRST  (1u << 18)  // zera o monitor; precisa voltar a 0 para contar de novo
#define ICACHE_CR_MISSMRST (1u << 19)
#define ICACHE_SR_BUSYF    (1u << 0)   // invalidação em curso (reset, CACHEINV ou EN: 1→0)

// Flash Bank2 base address
// STM32H562RG = 1 MB flash (DFU: 128 setores × 8KB). Bank1 0x08000000-0x0807FFFF,
// Bank2 0x08080000-0x080FFFFF. O valor antigo 0x08100000 (chip de 2MB) está FORA
// da flash → leitura travava o barramento AHB (bus stall, sem fault).
#define FLASH_BANK2_BASE  0x08080000UL
#define FLASH_SECTOR_SIZE 0x00002000UL  // 8 KB por setor no H562

// ─── NVIC helpers (ARM Cortex-M33 NVIC — idêntico ao M4) ────────────────────
#define NVIC_ISER_BASE  0xE000E100UL
#define NVIC_IPR_BASE   0xE000E400UL
#define NVIC_ICPR_BASE  0xE000E280UL

static inline void nvic_enable_irq(uint8_t irq) noexcept {
    STM32_REG32(NVIC_ISER_BASE + (irq / 32u) * 4u) = (1u << (irq % 32u));
}

static inline void nvic_set_priority(uint8_t irq, uint8_t prio) noexcept {
    // Prioridade nos 4 bits superiores do byte IPR (como no STM32).
    // P3: máscara de 4 bits — prio > 15 sangrava para o byte IPR adjacente.
    volatile uint32_t* ipr = reinterpret_cast<volatile uint32_t*>(
        NVIC_IPR_BASE + (irq / 4u) * 4u);
    uint32_t sh = (irq % 4u) * 8u;
    *ipr = (*ipr & ~(0xFFu << sh)) | ((static_cast<uint32_t>(prio) & 0xFu) << (sh + 4u));
}

// IRQ numbers — STM32H562 (RM0481 §Table 87 / cmsis-device-h5 stm32h562xx.h)
// Valores confirmados contra TIM5_IRQn=48 etc.; scheduler usa TIM2/TIM8 sem ISR no caminho crítico.
// NOTE: STM32H562 has NO analog comparator (COMP) peripheral — confirmed
// in CMSIS header stm32h562xx.h (no COMP1_IRQn entry). IRQ64 = LPTIM1.
// Knock sensor must use an external comparator routed to a GPIO/EXTI line.
// IRQ_COMP1 is intentionally undefined; update knock.cpp when hardware is known.
#define IRQ_TIM2         45u   // TIM2 global (master timebase — reserved)
#define IRQ_TIM5         48u   // TIM5 global (CKP input capture)
#define IRQ_TIM1_CC      44u   // TIM1 capture/compare (ignition OC match)
#define IRQ_TIM3         46u   // TIM3 global (injection OC match)
#define IRQ_TIM4         47u   // TIM4 (PWM VVT — não usa IRQ)
#define IRQ_ADC1         37u   // ADC1 (IRQ separado do ADC2)
#define IRQ_ADC2         69u   // ADC2 (IRQ separado do ADC1)
#define IRQ_GPDMA1_CH0   27u   // GPDMA1 channel 0
#define IRQ_GPDMA1_CH1   28u   // GPDMA1 channel 1
#define IRQ_FDCAN1_IT0   39u   // FDCAN1 interrupt line 0
// SysTick não usa NVIC — configurado via SCB->SHP diretamente (ARM core)

// ─── USB DRD FS (RM0481 §52.7) ───────────────────────────────────────────────
// Base: APB2 @ 0x40016000
// Packet Buffer Area: 0x40016C00 (2 KB)
#define USB_BASE     0x40016000UL
// PMA base: USB_DRD_PMAADDR_NS = APB2PERIPH_BASE_NS + 0x6400 = 0x40016400
// Confirmed from stm32h562xx.h (was incorrectly 0x40016C00)
#define USB_PBA_BASE 0x40016400UL

// Channel/Endpoint registers (USB_CHEPxR) — one per endpoint
#define USB_CHEP0R  STM32_REG32(USB_BASE + 0x00UL)
#define USB_CHEP1R  STM32_REG32(USB_BASE + 0x04UL)
#define USB_CHEP2R  STM32_REG32(USB_BASE + 0x08UL)
#define USB_CHEP3R  STM32_REG32(USB_BASE + 0x0CUL)

// Control/Status registers
#define USB_CNTR    STM32_REG32(USB_BASE + 0x40UL)  // Control
#define USB_ISTR    STM32_REG32(USB_BASE + 0x44UL)  // Interrupt Status
#define USB_FNR     STM32_REG32(USB_BASE + 0x48UL)  // Frame Number
#define USB_DADDR   STM32_REG32(USB_BASE + 0x4CUL)  // Device Address
#define USB_BTABLE  STM32_REG32(USB_BASE + 0x50UL)  // Buffer Table base addr (in PBA words)
#define USB_LPMCSR  STM32_REG32(USB_BASE + 0x54UL)  // LPM Control/Status
#define USB_BCDR    STM32_REG32(USB_BASE + 0x58UL)  // Battery Charging Detect

// USB_CNTR bits
#define USB_CNTR_USBRST  (1u << 0)   // USB Reset (apply then clear)
#define USB_CNTR_PDWN    (1u << 1)   // Power down (1=off, 0=active)
#define USB_CNTR_FSUSP   (1u << 3)   // Force suspend
#define USB_CNTR_RESUME  (1u << 4)   // Resume request
#define USB_CNTR_RESETM  (1u << 10)  // Reset interrupt enable
#define USB_CNTR_SUSPM   (1u << 11)  // Suspend interrupt enable
#define USB_CNTR_WKUPM  (1u << 12)  // Wakeup interrupt enable
#define USB_CNTR_CTRM    (1u << 15)  // Correct Transfer interrupt enable

// USB_ISTR bits
#define USB_ISTR_EP_ID   (0xFu << 0) // Endpoint ID mask
#define USB_ISTR_DIR     (1u << 4)   // Direction (0=IN, 1=OUT/SETUP)
#define USB_ISTR_ESOF    (1u << 8)
#define USB_ISTR_SOF     (1u << 9)
#define USB_ISTR_RESET   (1u << 10)  // USB Reset received
#define USB_ISTR_SUSP    (1u << 11)  // Suspend
#define USB_ISTR_WKUP    (1u << 12)  // Wakeup
#define USB_ISTR_CTR     (1u << 15)  // Correct Transfer

// USB_DADDR bits
#define USB_DADDR_EF     (1u << 7)   // Enable function

// USB_CHEPxR bit fields
// EA[3:0]       bits 3:0   endpoint address
// STAT_TX[1:0]  bits 5:4   TX status: 00=disabled,01=stall,10=NAK,11=VALID
// DTOG_TX       bit 6      TX data toggle
// CTR_TX        bit 7      Correct TX (RC_W0)
// EP_KIND       bit 8      (0=normal, 1=double-buffer or STATUS_OUT for ctrl)
// EP_TYPE[1:0]  bits 10:9  00=Bulk, 01=Control, 10=Iso, 11=Interrupt
// SETUP         bit 11     SETUP packet flag (r/o)
// STAT_RX[1:0]  bits 13:12 RX status
// DTOG_RX       bit 14     RX data toggle
// CTR_RX        bit 15     Correct RX (RC_W0)
#define USB_EP_STAT_TX_DISABLED  (0u << 4)
#define USB_EP_STAT_TX_STALL     (1u << 4)
#define USB_EP_STAT_TX_NAK       (2u << 4)
#define USB_EP_STAT_TX_VALID     (3u << 4)
#define USB_EP_STAT_TX_MASK      (3u << 4)
#define USB_EP_DTOG_TX           (1u << 6)
#define USB_EP_CTR_TX            (1u << 7)
#define USB_EP_TYPE_BULK         (0u << 9)
#define USB_EP_TYPE_CTRL         (1u << 9)
#define USB_EP_TYPE_ISO          (2u << 9)
#define USB_EP_TYPE_INT          (3u << 9)
#define USB_EP_TYPE_MASK         (3u << 9)
#define USB_EP_SETUP             (1u << 11)
#define USB_EP_STAT_RX_DISABLED  (0u << 12)
#define USB_EP_STAT_RX_STALL     (1u << 12)
#define USB_EP_STAT_RX_NAK       (2u << 12)
#define USB_EP_STAT_RX_VALID     (3u << 12)
#define USB_EP_STAT_RX_MASK      (3u << 12)
#define USB_EP_DTOG_RX           (1u << 14)
#define USB_EP_CTR_RX            (1u << 15)
// Invariant bits that must be preserved (write 1) when writing CHEPxR:
#define USB_EP_INVARIANT         (USB_EP_CTR_RX | USB_EP_CTR_TX)

// RCC USB clock enable (APB2, bit 24)
#define RCC_APB2ENR_USBEN        (1u << 24)

// HSI48 — 48 MHz RC oscillator (clock source for USB DRD FS)
// Confirmed: RCC_CR bits 12/13 from stm32h562xx.h
#define RCC_CR_HSI48ON   (1u << 12)
#define RCC_CR_HSI48RDY  (1u << 13)

// RCC_CCIPR4: peripheral kernel clock source selectors
// Offset 0xE4 confirmed from stm32h562xx.h struct comment "Address offset: 0xE4"
#define RCC_CCIPR4            STM32_REG32(RCC_BASE + 0x0E4UL)
// USBSEL[1:0] at bits [5:4] (mask=0x30). Encoding per ST HAL (stm32h5xx_hal_rcc_ex.h):
//   00 = NOCLOCK (no USB clock!)   01 = PLL1Q   10 = PLL3Q   11 = HSI48
// NOTE: an earlier comment here wrongly said 00=HSI48 — writing 00 leaves USB with NO
// clock and enumeration never starts. The proven golden reference uses 11 = HSI48.
// Confirmed: RCC_CCIPR4_USBSEL_Pos=4, RCC_CCIPR4_USBSEL_Msk=0x30 from stm32h562xx.h
#define RCC_CCIPR4_USBSEL_MSK   (3u << 4u)
// HSI48 selection = 0b11 (set both bits)
#define RCC_CCIPR4_USBSEL_HSI48 (3u << 4u)

// GPIO AF10 for USB DP/DM (PA11/PA12)
#define GPIO_AF10  10u

// NVIC IRQ for USB DRD FS
// USB_DRD_FS_IRQn = 74 confirmed from stm32h562xx.h (was incorrectly 73)
#define IRQ_USB  74u

// ─── CRS (Clock Recovery System) ─────────────────────────────────────────────
// CRS_BASE_NS = APB1PERIPH_BASE_NS + 0x6000 = 0x40006000
#define CRS_BASE    0x40006000UL
#define CRS_CR      STM32_REG32(CRS_BASE + 0x00UL)
#define CRS_CFGR    STM32_REG32(CRS_BASE + 0x04UL)
#define CRS_ISR     STM32_REG32(CRS_BASE + 0x08UL)
#define CRS_ICR     STM32_REG32(CRS_BASE + 0x0CUL)
// CRS_CR bits
#define CRS_CR_CEN          (1u << 5u)   // Frequency error counter enable
#define CRS_CR_AUTOTRIMEN   (1u << 6u)   // Automatic HSI48 trimming enable
// CRS_CFGR fields (from stm32h562xx.h)
// RELOAD[15:0]: 47999 = 48MHz/1kHz(USB SOF) - 1
// FELIM[23:16]: 34 (frequency error limit, from WeAct example)
// SYNCSRC[29:28] per ST HAL: 00=GPIO, 01=LSE, 10=USB SOF. USB SOF = 0b10.
// NOTE: was wrongly 0b01 (LSE) — with LSE not running, CRS never trims HSI48.
#define CRS_CFGR_SYNCSRC_USB  (2u << 28u)

// ─── SDMMC1 (RM0481 §54) ────────────────────────────────────────────────────
// Base, offsets e posições de bit conferidos em stm32h562xx.h (ST): SDMMC1_BASE_NS =
// AHB4PERIPH_BASE_NS + 0x8000; clock enable em RCC_AHB4ENR bit 11; kernel clock em
// RCC_CCIPR4.SDMMC1SEL (bit 6: 0 = PLL1Q, reset; 1 = PLL2R).
#define SDMMC1_BASE      0x46008000UL
#define RCC_AHB4ENR      STM32_REG32(RCC_BASE + 0x094UL)
#define RCC_AHB4ENR_SDMMC1EN  (1u << 11)
#define RCC_CCIPR4_SDMMC1SEL  (1u << 6)
#define SDMMC1_POWER     STM32_REG32(SDMMC1_BASE + 0x00UL)
#define SDMMC1_CLKCR     STM32_REG32(SDMMC1_BASE + 0x04UL)
#define SDMMC1_ARG       STM32_REG32(SDMMC1_BASE + 0x08UL)
#define SDMMC1_CMD       STM32_REG32(SDMMC1_BASE + 0x0CUL)
#define SDMMC1_RESPCMD   STM32_REG32(SDMMC1_BASE + 0x10UL)
#define SDMMC1_RESP1     STM32_REG32(SDMMC1_BASE + 0x14UL)
#define SDMMC1_RESP2     STM32_REG32(SDMMC1_BASE + 0x18UL)
#define SDMMC1_RESP3     STM32_REG32(SDMMC1_BASE + 0x1CUL)
#define SDMMC1_RESP4     STM32_REG32(SDMMC1_BASE + 0x20UL)
#define SDMMC1_DTIMER    STM32_REG32(SDMMC1_BASE + 0x24UL)
#define SDMMC1_DLEN      STM32_REG32(SDMMC1_BASE + 0x28UL)
#define SDMMC1_DCTRL     STM32_REG32(SDMMC1_BASE + 0x2CUL)
#define SDMMC1_DCOUNT    STM32_REG32(SDMMC1_BASE + 0x30UL)
#define SDMMC1_STA       STM32_REG32(SDMMC1_BASE + 0x34UL)
#define SDMMC1_ICR       STM32_REG32(SDMMC1_BASE + 0x38UL)
#define SDMMC1_MASK      STM32_REG32(SDMMC1_BASE + 0x3CUL)
#define SDMMC1_ACKTIME   STM32_REG32(SDMMC1_BASE + 0x40UL)
#define SDMMC1_IDMACTRL  STM32_REG32(SDMMC1_BASE + 0x50UL)
#define SDMMC1_IDMABSIZE STM32_REG32(SDMMC1_BASE + 0x54UL)
#define SDMMC1_IDMABASER STM32_REG32(SDMMC1_BASE + 0x58UL)
#define SDMMC1_FIFO      STM32_REG32(SDMMC1_BASE + 0x80UL)

// SDMMC_POWER
#define SDMMC_POWER_PWRCTRL_ON  (3u << 0)
// SDMMC_CLKCR: SDMMC_CK = kernel / (2 * CLKDIV); CLKDIV = 0 passa o kernel direto.
#define SDMMC_CLKCR_CLKDIV_MSK  (0x3FFu << 0)
#define SDMMC_CLKCR_WIDBUS_4    (1u << 14)
#define SDMMC_CLKCR_HWFC_EN     (1u << 17)
// SDMMC_CMD
#define SDMMC_CMD_CMDTRANS      (1u << 6)
#define SDMMC_CMD_WAITRESP_NONE  (0u << 8)
#define SDMMC_CMD_WAITRESP_SHORT (1u << 8)
#define SDMMC_CMD_WAITRESP_LONG  (3u << 8)
#define SDMMC_CMD_CPSMEN        (1u << 12)
// SDMMC_DCTRL
#define SDMMC_DCTRL_DTEN        (1u << 0)
#define SDMMC_DCTRL_DTDIR       (1u << 1)
#define SDMMC_DCTRL_DBLOCKSIZE_512 (9u << 4)
// SDMMC_STA
#define SDMMC_STA_CCRCFAIL  (1u << 0)
#define SDMMC_STA_DCRCFAIL  (1u << 1)
#define SDMMC_STA_CTIMEOUT  (1u << 2)
#define SDMMC_STA_DTIMEOUT  (1u << 3)
#define SDMMC_STA_TXUNDERR  (1u << 4)
#define SDMMC_STA_RXOVERR   (1u << 5)
#define SDMMC_STA_CMDREND   (1u << 6)
#define SDMMC_STA_CMDSENT   (1u << 7)
#define SDMMC_STA_DATAEND   (1u << 8)
#define SDMMC_STA_DBCKEND   (1u << 10)
#define SDMMC_STA_DPSMACT   (1u << 12)
#define SDMMC_STA_CPSMACT   (1u << 13)
#define SDMMC_STA_BUSYD0    (1u << 20)
#define SDMMC_STA_IDMATE    (1u << 27)
#define SDMMC_STA_IDMABTC   (1u << 28)
// Só os flags de comando (CCRCFAIL, CTIMEOUT, CMDREND, CMDSENT): limpar o DATAEND junto
// faria uma transferência rápida terminar sem ninguém ver.
#define SDMMC_ICR_CMD       ((1u << 0) | (1u << 2) | (1u << 6) | (1u << 7))
// Todos os flags de status limpáveis: bits 0..11, 21..28 (ICR em SDMMC_ICR_*)
#define SDMMC_ICR_ALL       (0x1FE00FFFu)
// SDMMC_IDMACTRL
#define SDMMC_IDMACTRL_IDMAEN  (1u << 0)
