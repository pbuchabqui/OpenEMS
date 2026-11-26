#include <cstdint>

extern "C" int main();
extern "C" void __libc_init_array();

extern "C" uint32_t _estack;
extern "C" uint32_t _sidata;
extern "C" uint32_t _sdata;
extern "C" uint32_t _edata;
extern "C" uint32_t _sbss;
extern "C" uint32_t _ebss;

extern "C" void Default_Handler();
extern "C" [[noreturn]] void Reset_Handler();
namespace ems::hal { void out_pins_hw_init() noexcept; }
extern "C" void SysTick_Handler()            noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void ADC1_IRQHandler()            noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void ADC2_IRQHandler()            noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void GPDMA1_Channel0_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void GPDMA1_Channel1_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void TIM1_CC_IRQHandler()         noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void TIM2_IRQHandler()            noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void TIM3_IRQHandler()            noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void TIM5_IRQHandler()            noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void USB_IRQHandler()             noexcept __attribute__((weak, alias("Default_Handler")));
extern "C" void EXTI5_IRQHandler()          noexcept __attribute__((weak, alias("Default_Handler")));

extern "C" void _init() {}
extern "C" void _fini() {}

/* Handlers marcados .fastrun: no linker atual a seção .fastrun fica em FLASH (linker/stm32h562.ld),
 * não em SRAM. A errata ES0565 §2.2.33 é contornada fazendo a 1ª operação de Flash no boot, antes
 * de habilitar o TIM5 (main_stm32.cpp: nvm_boot_first_op). */
extern "C" void Default_Handler() __attribute__((section(".fastrun")));
extern "C" [[noreturn]] void Reset_Handler() __attribute__((section(".fastrun")));

extern "C" void Default_Handler() {
    // Trigger SYSRESETREQ so an unhandled IRQ resets the MCU instead of hanging.
    *reinterpret_cast<volatile uint32_t*>(0xE000ED0Cu) = 0x05FA0004u;
    while (true) { }
}

extern "C" [[noreturn]] void Reset_Handler() {
    /* 1. Desactivar IRQs e corrigir VTOR — DFU jump pode deixar VTOR errado */
    __asm__ volatile ("cpsid i");
    *reinterpret_cast<volatile uint32_t*>(0xE000ED08u) = 0x08000000u;  // VTOR = Flash

    /* 2. Kick WWDG imediatamente (hardware WWDG activo desde reset) */
    *reinterpret_cast<volatile uint32_t*>(0x40002C00u) = 0x7Fu;  // WWDG_CR refresh

    /* 2b. INJ/IGN em LOW o mais cedo possível (antes das esperas de clock). Só RCC_AHB2ENR1 + GPIO
     * MODER/BSRR; funciona em HSI16. Na RGT6, PA15 (JTDI com pull-up) ficaria HIGH até aqui. */
    ems::hal::out_pins_hw_init();

    /* 3. Forcar SYSCLK = HSI16
     * OBRIGATORIO: activar HSI16 primeiro (DFU pode ter desligado para usar PLL/HSE)
     * RCC_CR @ 0x44020C00: HSION=bit0, HSIRDY=bit1
     * RCC_CFGR1 @ 0x44020C1C: SW[1:0]=bits[1:0], SWS[1:0]=bits[4:3] */
    {
        volatile uint32_t* rcc_cr  = reinterpret_cast<volatile uint32_t*>(0x44020C00u);
        volatile uint32_t* cfgr1   = reinterpret_cast<volatile uint32_t*>(0x44020C1Cu);

        // 3a. Ligar HSI16 e aguardar pronto
        *rcc_cr |= (1u << 0u);  // HSION = 1
        for (volatile uint32_t t = 20000u; t > 0u; --t) {
            if (*rcc_cr & (1u << 1u)) break;  // aguardar HSIRDY
        }

        // 3b. Mudar SYSCLK para HSI16 e aguardar
        *cfgr1 = (*cfgr1 & ~0x3u);              // SW[1:0] = 00 (HSI16)
        for (volatile uint32_t t = 10000u; t > 0u; --t) {
            if ((*cfgr1 & (3u << 3)) == 0u) break; // aguardar SWS=00
        }
        // Desligar PLL1 (liberta energia, confirma HSI16 exclusivo)
        // NAO alterar Flash latency aqui: VOS3 (default reset) exige >=1WS a 16MHz
        *reinterpret_cast<volatile uint32_t*>(0x44020C00u) &= ~(1u << 24u); // PLL1ON=0

        // Reset prescalers AHB/APB1/APB2 para 1 (DFU pode ter configurado divisores)
        // CFGR2 @ 0x44020C20: HPRE[3:0]=0, PPRE1[6:4]=0, PPRE2[10:8]=0 -> todos /1
        volatile uint32_t* cfgr2 = reinterpret_cast<volatile uint32_t*>(0x44020C20u);
        *cfgr2 &= ~0x77Fu;  // limpar HPRE+PPRE1+PPRE2

        // USART1 clock = hsi_ker_ck directamente (independente de prescalers)
        // CCIPR1 @ 0x44020CD8: USART1SEL[2:0] = 011 = hsi_ker_ck (HSI64/HSIDIV, reset /2 = 32 MHz)
        volatile uint32_t* ccipr1 = reinterpret_cast<volatile uint32_t*>(0x44020CD8u);
        *ccipr1 = (*ccipr1 & ~0x7u) | 0x3u;
    }

    /* 3. Copia .data para RAM */
    const uint32_t* src = &_sidata;
    for (uint32_t* d = &_sdata; d < &_edata; ++d, ++src) {
        *d = *src;
    }
    /* Zera .bss */
    for (uint32_t* d = &_sbss; d < &_ebss; ++d) {
        *d = 0u;
    }
    __libc_init_array();
    static_cast<void>(main());
    while (true) { }
}

using Handler = void (*)();

extern "C" __attribute__((section(".isr_vector"), used))
Handler const g_vector_table[] = {
    reinterpret_cast<Handler>(&_estack),
    Reset_Handler,
    Default_Handler,
    Default_Handler,
    Default_Handler,
    Default_Handler,
    Default_Handler,
    nullptr, nullptr, nullptr, nullptr,
    Default_Handler,
    Default_Handler,
    nullptr,
    Default_Handler,
    SysTick_Handler,
    // IRQ0..IRQ15
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    // IRQ16..IRQ31
    EXTI5_IRQHandler, Default_Handler, Default_Handler, Default_Handler,   // IRQ16=EXTI5 (H5: uma IRQ por linha)
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,   // IRQ23=EXTI12
    Default_Handler, Default_Handler, Default_Handler, GPDMA1_Channel0_IRQHandler,
    GPDMA1_Channel1_IRQHandler, Default_Handler, Default_Handler, Default_Handler,
    // IRQ32..IRQ47
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, ADC1_IRQHandler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    TIM1_CC_IRQHandler, TIM2_IRQHandler, TIM3_IRQHandler, Default_Handler, // IRQ44=TIM1_CC, 45=TIM2, 46=TIM3, 47=TIM4
    // IRQ48..IRQ63
    TIM5_IRQHandler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    // IRQ64..IRQ69  (64=LPTIM1, 65=TIM8_BRK, 66=TIM8_UP, 67=TIM8_TRG, 68=TIM8_CC, 69=ADC2)
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, ADC2_IRQHandler,
    // IRQ70..IRQ74  (73=TIM17, 74=USB DRD FS)
    // USB_DRD_FS_IRQn=74 confirmed from stm32h562xx.h
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, USB_IRQHandler,
};

static_assert((sizeof(g_vector_table) / sizeof(g_vector_table[0])) >= (16u + 74u + 1u),
              "STM32H562 vector table must include USB IRQ74");
