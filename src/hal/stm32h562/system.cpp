/**
 * @file hal/stm32h562/system.cpp
 * @brief Clock (PLL → 250 MHz), SysTick (1 ms), IWDG (10 s no boot, ~0,8 s em runtime)
 *        para STM32H562RGT6 — substitui runtime STM32 runtime.
 *
 * Configuração de clock:
 *   HSE  =  8 MHz (cristal externo)
 *   PLL1: M=2, N=125, P=2  →  (8 / 2) × 125 / 2 = 250 MHz  (exato)
 *   SYSCLK = 250 MHz
 *   HCLK   = 250 MHz  (AHB prescaler = 1)
 *   APB1   = 125 MHz  (APB1 prescaler = 2)
 *   APB2   = 125 MHz  (APB2 prescaler = 2)
 *   Timers APB2 (TIM1): 250 MHz  (timer doubler ativo quando PPRE2 ≠ 1)
 *   Timers APB1 (TIM3/4/5/6): 250 MHz
 *
 * IWDG a 32 kHz LSI, prescaler /256 (125 Hz): boot RLR=1249 → 10 s; runtime RLR=99 → ~0,8 s.
 */

#ifndef EMS_HOST_TEST

#include "hal/system.h"
#include "hal/regs.h"

// ── Variável global de contagem SysTick ─────────────────────────────────────
static volatile uint32_t g_systick_ms = 0u;

	// Reload value para 1 ms a 250 MHz (SysTick usa HCLK)
static constexpr uint32_t kSysTickReload = 250000u - 1u;  // 1 ms

// ── SysTick_Handler ──────────────────────────────────────────────────────────
// Chamado a cada 1 ms pelo SysTick timer (ARM core, prioridade configurável).
// Hook fraco: o scheduler (engine/ecu_sched.cpp) o sobrescreve para rodar os watchdogs de
// dwell/injetor a cada 1 ms, independente do laço principal. O HAL não inclui ENGINE.
extern "C" __attribute__((weak)) void ecu_sched_systick_hook(void) noexcept {}

extern "C" void SysTick_Handler(void) noexcept {
    ++g_systick_ms;
    ecu_sched_systick_hook();
}

// ── API pública ───────────────────────────────────────────────────────────────

uint32_t millis(void) noexcept {
    // Leitura atômica: uint32_t em ARM é leitura de uma instrução (LDR).
    return g_systick_ms;
}

uint32_t micros(void) noexcept {
    // Combina contagem de ms com o valor atual do SysTick (conta regressiva).
    // SysTick CVR: valor atual do contador (decresce de kSysTickReload a 0).
    // µs = ms × 1000 + (kSysTickReload - CVR) / 250
    //   onde 250 = kSysTickReload / 1000 = ciclos por µs @ 250 MHz.
    // ms e CVR são lidos em instantes diferentes: se o SysTick recarrega entre os dois, ms fica
    // velho e CVR já é pequeno → micros() voltava ~1 ms. Re-lê até ms estável e, se a exceção do
    // SysTick ainda está pendente (PENDSTSET, ICSR bit 26; ISR atrasada/mascarada), soma 1 ms.
    uint32_t ms, ms2, cvr;
    bool pend;
    do {
        ms = g_systick_ms;
        cvr = *reinterpret_cast<volatile uint32_t*>(0xE000E018u);                // SysTick CVR
        pend = ((*reinterpret_cast<volatile uint32_t*>(0xE000ED04u) >> 26u) & 1u) != 0u;  // ICSR
        ms2 = g_systick_ms;
    } while (ms != ms2);
    // Pendente com ms estável = o handler ainda não rodou (mascarado). O CVR lido acima pode
    // ser de ANTES do reload (quase 1 ms decorrido): somado ao ms+1 adiantava ~1 ms. Relido
    // aqui ele é com certeza de depois do reload.
    if (pend) {
        ++ms;
        cvr = *reinterpret_cast<volatile uint32_t*>(0xE000E018u);
    }
    const uint32_t elapsed_us = (kSysTickReload - cvr) / 250u;
    return ms * 1000u + elapsed_us;
}

void iwdg_kick(void) noexcept {
    IWDG_KR = IWDG_KR_REFRESH;
}

bool boot_reset_was_power_on(void) noexcept {
    const bool por = (RCC_RSR & RCC_RSR_BORRSTF) != 0u;
    RCC_RSR = RCC_RSR_RMVF;
    return por;
}

uint32_t chip_idcode(void) noexcept {
    // DBGMCU_BASE = 0x44024000 (stm32h562xx.h); IDCODE no offset 0, legível pela CPU.
    return *reinterpret_cast<volatile const uint32_t*>(0x44024000u);
}

bool system_clock_ok(void) noexcept {
    return (RCC_CFGR1 & (7u << 3)) == RCC_CFGR1_SWS_PLL1;
}

// ── ICACHE ───────────────────────────────────────────────────────────────────
#ifndef EMS_ICACHE
#define EMS_ICACHE 1
#endif

// Espera o fim de uma invalidação (BUSYF). Habilitar durante ela faz os acessos serem tratados como
// não-cacheáveis (RM0481 §8.4.5) e tira o determinismo. Limitado: nunca trava o boot.
// Só existe com o ICACHE compilado (com EMS_ICACHE=0 ficaria sem uso, e -Werror a recusaria).
#if EMS_ICACHE
static void icache_wait_idle(void) noexcept {
    for (uint32_t n = 100000u; (ICACHE_SR & ICACHE_SR_BUSYF) != 0u; --n) {
        if (n == 0u) { break; }
    }
}
#endif

void icache_enable(void) noexcept {
#if EMS_ICACHE
    icache_wait_idle();   // o reset dispara uma invalidação
    ICACHE_CR |= ICACHE_CR_HITMEN | ICACHE_CR_MISSMEN;   // monitores (RST em 0 = contando)
    ICACHE_CR |= ICACHE_CR_EN;
#endif
}

bool icache_suspend(void) noexcept {
#if EMS_ICACHE
    if ((ICACHE_CR & ICACHE_CR_EN) == 0u) { return false; }
    ICACHE_CR &= ~ICACHE_CR_EN;   // desligar invalida o cache inteiro (RM0481 §8.4.5)
    return true;
#else
    return false;
#endif
}

void icache_resume(bool was_enabled) noexcept {
#if EMS_ICACHE
    if (!was_enabled) { return; }
    icache_wait_idle();
    ICACHE_CR |= ICACHE_CR_EN;
#else
    static_cast<void>(was_enabled);
#endif
}

uint32_t icache_hits(void) noexcept { return ICACHE_HMONR; }
uint32_t icache_misses(void) noexcept { return ICACHE_MMONR; }
bool icache_is_enabled(void) noexcept { return (ICACHE_CR & ICACHE_CR_EN) != 0u; }

// Os monitores SATURAM (hit em 2^32-1, miss em 65535) e não dão a volta (RM0481 §8.4.12): a 250 MHz o de
// hit enche em ~17 s. Zerar antes de cada janela de medida.
void icache_monitors_reset(void) noexcept {
    ICACHE_CR |= ICACHE_CR_HITMRST | ICACHE_CR_MISSMRST;
    ICACHE_CR &= ~(ICACHE_CR_HITMRST | ICACHE_CR_MISSMRST);   // soltar o reset libera a contagem
}

// ── Inicialização do sistema ──────────────────────────────────────────────────

void system_stm32_init(void) noexcept {
    // ── 0. VOS0: obrigatório ANTES de subir para 250 MHz ─────────────────
    // Reset default é VOS3 (máx ~100 MHz). VOS0 (11b) permite até 250 MHz.
    // Timeout não-fatal: VOSRDY pode demorar até ~1ms; continuar sem crash
    // caso o periférico PWR não confirme (e.g. primeiro boot após DFU).
    PWR_VOSCR = (PWR_VOSCR & ~PWR_VOSCR_VOS_MSK) | PWR_VOSCR_VOS0;
    for (uint32_t n = 200000u; (PWR_VOSSR & PWR_VOSSR_VOSRDY) == 0u; --n) {
        if (n == 0u) { break; }  // não-fatal: continua sem VOSRDY confirmado
    }

    // ── 1. Habilitar HSE e aguardar estabilização ─────────────────────────
    RCC_CR |= RCC_CR_HSEON;
    for (uint32_t n = 500000u; (RCC_CR & RCC_CR_HSERDY) == 0u; --n) {
        if (n == 0u) { break; }  // não-fatal: continua sem HSE
    }

    // ── 1a. Habilitar HSI48 para USB DRD FS (48 MHz) ─────────────────────
    RCC_CR |= RCC_CR_HSI48ON;
    for (uint32_t n = 100000u; (RCC_CR & RCC_CR_HSI48RDY) == 0u; --n) {
        if (n == 0u) { break; }  // não-fatal
    }

    // ── 2. Flash latency + WRHIGHFREQ antes de aumentar clock ────────────
    // 5 WS + WRHIGHFREQ=0b10 exigidos para 150<HCLK≤250 MHz @ VOS0 (RM0481 §7.3.3).
    // Sem WRHIGHFREQ a flash retorna lixo a 250MHz (crash após switch p/ PLL).
    FLASH_ACR = (FLASH_ACR & ~(0xFu | FLASH_ACR_WRHIGHFREQ_MSK))
              | FLASH_ACR_LATENCY_5WS
              | FLASH_ACR_WRHIGHFREQ_250
              | FLASH_ACR_PRFTEN;
    for (uint32_t n = 100000u; (FLASH_ACR & 0xFu) != 5u; --n) {
        if (n == 0u) { break; }  // não-fatal
    }

    // ── 3. Configurar PLL1: HSE=8 MHz / M=2 × N=125 / P=2 = 250 MHz ────
    // Configuração confirmada por WeAct SystemClock_Config (PLLM=2, PLLN=125, PLLP=2)
    //   VCO input  = 8 MHz / 2 = 4 MHz  (PLL1RGE=10b, range 4-8 MHz)
    //   VCO output = 4 MHz × 125 = 500 MHz (wide range, max 960 MHz ✓)
    //   SYSCLK     = 500 MHz / 2 = 250 MHz
    // PLL1CFGR:
    //   [1:0]  PLL1SRC=11b (HSE) — RM0481: 00=none, 01=HSI, 10=CSI, 11=HSE.
    //          BUG ANTERIOR: usava 01b achando que era HSE, mas 01b é HSI →
    //          VCO input fora do range → PLL1RDY nunca setava → SYSCLK ficava
    //          em HSI 32MHz (8x lento; boot de ~6s virava ~47s).
    //   [3:2]  PLL1RGE=10b (4-8 MHz VCI input range)
    //   [5]    PLL1VCOSEL=0 (wide VCO range 192-960 MHz)
    //   [13:8] PLL1M=2
    //   [16]   PLL1PEN=1 (enable P output for SYSCLK)
    RCC_PLL1CFGR = (3u << 0)    // PLL1SRC = 11b = HSE
                 | (2u << 2)    // PLL1RGE = 10b (4-8 MHz input)
                 | (0u << 5)    // PLL1VCOSEL = 0 (wide, 192-960 MHz)
                 | (2u << 8)    // PLL1M = 2
                 | (1u << 16)   // PLL1PEN = 1
                 | (1u << 17);  // PLL1QEN = 1 (saída Q → kernel clock do FDCAN)
    // PLL1DIVR (campos guardam divisor−1, cf. __HAL_RCC_PLL1_CONFIG):
    //   [8:0]  PLL1N=124 → ×125 (VCO = 500 MHz)
    //   [15:9] PLL1P=1   → ÷2   (SYSCLK = 250 MHz)
    //   [22:16] PLL1Q=7  → ÷8   (FDCAN kernel = 62,5 MHz, o que can.cpp assume no NBTP)
    // BUG ANTERIOR: P=0 → ÷1 → SYSCLK = 500 MHz (2× o máximo!) → lockup
    // instantâneo no switch; os guards passavam porque o PLL trava normalmente.
    RCC_PLL1DIVR = (124u << 0)   // N = 125
                 | (1u << 9)     // P = 2
                 | (7u << 16);   // Q = 8

    // ── 4. Ligar PLL1 e aguardar lock ────────────────────────────────────
    RCC_CR |= RCC_CR_PLL1ON;
    for (uint32_t n = 200000u; (RCC_CR & RCC_CR_PLL1RDY) == 0u; --n) {
        if (n == 0u) { break; }  // não-fatal: continua sem PLL (HSI16)
    }

    // ── 5. Configurar prescalers AHB/APB — ficam no CFGR2 no H5! ─────────
    // BUG ANTERIOR: escrevia no CFGR1 (que é SW/SWS/MCO) — os prescalers nunca
    // eram configurados (tudo /1) e bits espúrios entravam no CFGR1.
    // CFGR2: HPRE[3:0], PPRE1[6:4], PPRE2[10:8]. PPRE=100b → /2.
    // Timer clock = 2×APB = HCLK = 250 MHz (timer doubler activo quando PPRE≠1)
    RCC_CFGR2 = (0u << 0)    // HPRE = 0   → HCLK = SYSCLK = 250 MHz
              | (4u << 4)    // PPRE1 = 100b → APB1 = 125 MHz
              | (4u << 8);   // PPRE2 = 100b → APB2 = 125 MHz

    // ── 6. Selecionar PLL1 como SYSCLK — SÓ com pré-condições confirmadas ─
    // Guards: sem eles, trocar p/ 250MHz com VOS/flash/PLL errado mata o core
    // sem fault (lockup) e sem diagnóstico. Se algum guard falhar, fica em HSI
    // (vivo, USB ok) e o relatório de boot via CDC mostra qual registo falhou.
    {
        const bool pll_ok  = (RCC_CR & RCC_CR_PLL1RDY) != 0u;
        const bool acr_ok  = (FLASH_ACR & (0xFu | FLASH_ACR_WRHIGHFREQ_MSK))
                             == (FLASH_ACR_LATENCY_5WS | FLASH_ACR_WRHIGHFREQ_250);
        const bool vos_ok  = (PWR_VOSSR & PWR_VOSSR_VOSRDY) != 0u
                          && (PWR_VOSSR & PWR_VOSSR_ACTVOS_MSK) == PWR_VOSSR_ACTVOS_VOS0;
        if (pll_ok && acr_ok && vos_ok) {
            RCC_CFGR1 = (RCC_CFGR1 & ~0x7u) | RCC_CFGR1_SW_PLL1;
            for (uint32_t n = 100000u; (RCC_CFGR1 & (7u << 3)) != RCC_CFGR1_SWS_PLL1; --n) {
                if (n == 0u) { break; }  // não-fatal
            }
            // USART1 em PCLK2 (125 MHz): o startup o deixa em hsi_ker_ck (011); aqui volta para 000 = PCLK2.
            // uart0_init() calcula o BRR a partir do SYSCLK real.
            if ((RCC_CFGR1 & (7u << 3)) == RCC_CFGR1_SWS_PLL1) {
                RCC_CCIPR1 &= ~0x7u;
            }
            // FDCAN em PLL1Q (62,5 MHz). O reset de FDCANSEL é 00 = HSE (8 MHz), o que deixaria
            // o NBTP de can.cpp errado por um fator de 7,8. Sem PLL fica em HSE (can inoperante).
            RCC_CCIPR5 = (RCC_CCIPR5 & ~RCC_CCIPR5_FDCANSEL_MSK) | RCC_CCIPR5_FDCANSEL_PLL1Q;
        }
    }

    // ── 6b. ICACHE: depois do clock final e com a Flash em 5 WS. Cada gravação de Flash o suspende ──
    // (flash_unlock_bank2/flash_lock_bank2); fora delas o código roda cacheado, sem variar com o prefetch.
    icache_enable();

    // ── 7. Habilitar clocks dos GPIOs ────────────────────────────────────
    // STM32H562VGT6 (LQFP100): GPIOA-E disponíveis
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOAEN
                  | RCC_AHB2ENR1_GPIOBEN
                  | RCC_AHB2ENR1_GPIOCEN
                  | RCC_AHB2ENR1_GPIODEN
                  | RCC_AHB2ENR1_GPIOEEN;

    // ── 7b. Garantir que SECCFGR permite acesso a todos os periféricos ──
    // No STM32H5, o GTZC pode bloquear escritas a periféricos mesmo com
    // TZEN=0. A configuração de fábrica (boot ROM) pode marcar alguns como
    // Secure. Escrevemos 0 em todos os SECCFGR para os tornar Non-Secure.
    // GTZC1EN no AHB1ENR bit 24 — obrigatório activar ANTES de escrever.
    {
        volatile uint32_t* ahb1enr = reinterpret_cast<volatile uint32_t*>(0x44020C88u);
        *ahb1enr |= (1u << 24u);       // GTZC1EN
        for (volatile int i = 0; i < 4; ++i) {}
        *reinterpret_cast<volatile uint32_t*>(0x40032410u) = 0u;  // SECCFGR1 = todos NS
        *reinterpret_cast<volatile uint32_t*>(0x40032414u) = 0u;  // SECCFGR2 = todos NS
        *reinterpret_cast<volatile uint32_t*>(0x40032418u) = 0u;  // SECCFGR3 = todos NS
    }

    // ── 8. Configurar SysTick @ 1 ms ─────────────────────────────────────
    // ARM SysTick registers (CMSIS):
    //   0xE000E010 = STK_CTRL  (ENABLE | TICKINT | CLKSRC=processor)
    //   0xE000E014 = STK_LOAD
    //   0xE000E018 = STK_VAL
    volatile uint32_t* stk_load = reinterpret_cast<volatile uint32_t*>(0xE000E014u);
    volatile uint32_t* stk_val  = reinterpret_cast<volatile uint32_t*>(0xE000E018u);
    volatile uint32_t* stk_ctrl = reinterpret_cast<volatile uint32_t*>(0xE000E010u);

    *stk_load = kSysTickReload;
    *stk_val  = 0u;
    // CLKSRC=1 (processor clock), TICKINT=1 (interrupt enable), ENABLE=1
    *stk_ctrl = (1u << 2) | (1u << 1) | (1u << 0);

    // SysTick priority: prio 11
    // ARM: SCB->SHP[11] = priority for SysTick (offset 0xE000ED23)
    *reinterpret_cast<volatile uint8_t*>(0xE000ED23u) = static_cast<uint8_t>(11u << 4u);

    // ── 9. CRS — sincroniza HSI48 com USB SOF ────────────────────────────
    // HSI48 sem CRS tem ±1.5% de desvio — fora da tolerancia USB FS (±0.25%).
    // CRS trima HSI48 usando USB SOF (1 kHz) para < 0.1% de desvio.
    // Confirmado: WeAct SystemClock_Config activa CRS com SYNCSRC=USB.
    RCC_APB1LENR |= RCC_APB1LENR_CRSEN;
    // RELOAD = 48MHz/1kHz - 1 = 47999; FELIM = 34; SYNCSRC = USB SOF (10b)
    CRS_CFGR = (47999u)
             | (34u << 16)
             | CRS_CFGR_SYNCSRC_USB;
    CRS_CR |= CRS_CR_CEN | CRS_CR_AUTOTRIMEN;

    // ── 10. IWDG ≈ 10 s durante boot (estreitado p/ ~0,8 s no main loop) ──
    IWDG_KR  = IWDG_KR_START;
    IWDG_KR  = IWDG_KR_ACCESS;
    IWDG_PR  = IWDG_PR_DIV256;
    IWDG_RLR = IWDG_RLR_10S;
    for (uint32_t n = 10000u; (IWDG_SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0u; --n) {
        if (n == 0u) { break; }
    }
    IWDG_KR  = IWDG_KR_REFRESH;
}

#else  // EMS_HOST_TEST

#include "hal/system.h"
#include <cstdint>
static uint32_t g_mock_ms = 0u;
void system_stm32_init(void) noexcept { }
void iwdg_kick(void) noexcept { }
uint32_t millis(void) noexcept { return g_mock_ms; }
uint32_t micros(void) noexcept { return g_mock_ms * 1000u; }
uint32_t icache_hits(void) noexcept { return 1000u; }
uint32_t icache_misses(void) noexcept { return 7u; }
bool icache_is_enabled(void) noexcept { return true; }
static uint32_t g_mock_icache_resets = 0u;
void icache_monitors_reset(void) noexcept { ++g_mock_icache_resets; }
uint32_t host_icache_monitor_resets(void) noexcept { return g_mock_icache_resets; }
void host_set_millis(uint32_t ms) noexcept { g_mock_ms = ms; }
void host_advance_millis(uint32_t dt) noexcept { g_mock_ms += dt; }
static bool g_mock_clock_ok = true;
bool system_clock_ok(void) noexcept { return g_mock_clock_ok; }
bool boot_reset_was_power_on(void) noexcept { return false; }
uint32_t chip_idcode(void) noexcept { return 0x10076484u; }  // mock: leitura real da placa (Rev X, DEV_ID 0x484)
void host_set_clock_ok(bool ok) noexcept { g_mock_clock_ok = ok; }

#endif  // EMS_HOST_TEST
