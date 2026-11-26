/**
 * @file hal/stm32h562/uart.cpp
 * @brief USART1 @ 115200 baud para STM32H562RGT6
 *        Substitui hal/uart.cpp da versão STM32 (Serial STM32 runtime).
 *
 * Pinos: PA9 (USART1_TX), PA10 (USART1_RX) — AF7
 * (PA2/PA3 reservados para ADC1_IN3/IN4 — sensores MAP e MAF)
 * (PB10 é o PWM do EWG, TIM2_CH3; INJ3/INJ4 ficam em PC10/PC11, ver out_pins.h)
 *
 * Clock USART1: PCLK2 = 125 MHz (HCLK/2) com o PLL; HSI (hsi_ker_ck, 32 MHz) se o PLL não subiu.
 * BRR = clock / baud = 125,000,000 / 115,200 = 1085
 *   Erro: 125,000,000 / 1085 = 115,207 bps → erro < 0.01%
 *
 * RX Buffer circular (software) para recepção sem bloqueio.
 * TX: polling com fila curta para manter a UI fora do caminho crítico.
 */

#ifndef EMS_HOST_TEST

#include "hal/uart.h"
#include "hal/regs.h"

// ── Clock USART para cálculo BRR ─────────────────────────────────────────────
// system_init() põe USART1 em PCLK2 quando o PLL assume o SYSCLK (APB2 = 125 MHz).
// HAL-2: sem PLL o SYSCLK fica no HSI — o H5 tem HSI64 (não "HSI16"), com HSIDIV de
// reset (/2) → SYSCLK 32 MHz, APB2 /1 → PCLK2 32 MHz. O valor 16 MHz anterior dava
// BRR metade → baud real 2× o pedido, UART ilegível exatamente no modo degradado.
static constexpr uint32_t kUartClockPllHz = 125000000u;
static constexpr uint32_t kUartClockHsiHz = 32000000u;

// ── Buffer RX circular ───────────────────────────────────────────────────────
static constexpr uint8_t  kRxBufSize = 128u;
static uint8_t  g_rx_buf[kRxBufSize] = {};
static volatile uint8_t g_rx_head = 0u;  // read pointer (consumer)
static volatile uint8_t g_rx_tail = 0u;  // write pointer (producer)

// ── Buffer TX circular ───────────────────────────────────────────────────────
static constexpr uint16_t kTxBufSize = 256u;
static constexpr uint16_t kTxBufMask = kTxBufSize - 1u;
static uint8_t  g_tx_buf[kTxBufSize] = {};
static uint16_t g_tx_head = 0u;  // write pointer
static uint16_t g_tx_tail = 0u;  // read pointer

namespace ems::hal {

void uart0_init(uint32_t baud) noexcept {
    // ── 1. Habilitar clock USART1 (APB2) ────────────────────────────────
    RCC_APB2ENR |= RCC_APB2ENR_USART1EN;

    // ── 2. Configurar pinos PA9 (TX) e PA10 (RX) — AF7 ─────────────────
    gpio_set_af(&GPIOA_MODER, &GPIOA_AFRL, &GPIOA_AFRH, &GPIOA_OSPEEDR, 9u, GPIO_AF7);
    gpio_set_af(&GPIOA_MODER, &GPIOA_AFRL, &GPIOA_AFRH, &GPIOA_OSPEEDR, 10u, GPIO_AF7);

    // Pull-up em PA10 (RX): pino flutuante gera bytes fantasma que contaminam USB TX
    GPIOA_PUPDR = (GPIOA_PUPDR & ~(0x3u << (10u * 2u))) | (0x1u << (10u * 2u));

    // ── 3. Configurar USART1 ─────────────────────────────────────────────
    USART1_CR1 = 0u;   // desabilita durante config

    // BRR: divisão direta (OVER8=0 → 16× oversampling, padrão)
    const uint32_t uart_clk = ((RCC_CFGR1 & (7u << 3)) == RCC_CFGR1_SWS_PLL1)
                                  ? kUartClockPllHz : kUartClockHsiHz;
    USART1_BRR = uart_clk / baud;

    USART1_CR2 = 0u;   // 1 stop bit, sem LIN, sem clock síncrono
    USART1_CR3 = 0u;   // sem hardware flow control

    // Habilitar TX e periférico; RX desabilitado até uart0_enable_rx()
    // PA10 flutuante gera bytes fantasma que contaminam USB CDC TX
    // FIFOEN: FIFOs de 8 entradas — TXE/RXNE viram TXFNF/RXFNE (mesmos bits),
    // permitindo top-up de até 8 bytes por chamada não-bloqueante.
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_FIFOEN;
}

void uart0_poll_rx(uint16_t max_bytes) noexcept {
    for (uint16_t i = 0u; i < max_bytes; ++i) {
        const uint32_t isr = USART1_ISR;
        // Clear error flags first — FE/NE/ORE from floating RX pin
        if (isr & (USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE | USART_ISR_PE)) {
            USART1_ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF | USART_ICR_PECF;
            if (isr & USART_ISR_RXNE) {
                (void)USART1_RDR;  // discard byte with error
            }
            continue;
        }
        if ((isr & USART_ISR_RXNE) == 0u) { break; }
        const uint8_t byte = static_cast<uint8_t>(USART1_RDR & 0xFFu);
        const uint8_t next = static_cast<uint8_t>((g_rx_tail + 1u) % kRxBufSize);
        if (next != g_rx_head) {
            g_rx_buf[g_rx_tail] = byte;
            g_rx_tail = next;
        }
    }
}

bool uart0_tx_ready() noexcept {
    return (USART1_ISR & USART_ISR_TXE) != 0u;
}

bool uart0_tx_byte(uint8_t byte) noexcept {
    // Aguarda TXE (transmit register empty) — bloqueante com timeout
    constexpr uint32_t kTimeout = 100000u;
    for (uint32_t i = 0u; i < kTimeout; ++i) {
        if (USART1_ISR & USART_ISR_TXE) {
            USART1_TDR = static_cast<uint32_t>(byte);
            return true;
        }
    }
    return false;  // timeout
}

bool uart0_rx_available() noexcept {
    return g_rx_head != g_rx_tail;
}

bool uart0_rx_pop(uint8_t& byte) noexcept {
    if (g_rx_head == g_rx_tail) { return false; }
    byte = g_rx_buf[g_rx_head];
    g_rx_head = static_cast<uint8_t>((g_rx_head + 1u) % kRxBufSize);
    return true;
}

bool uart0_tx_push(uint8_t byte) noexcept {
    const uint16_t next = static_cast<uint16_t>((g_tx_head + 1u) & kTxBufMask);
    if (next == g_tx_tail) { return false; }
    g_tx_buf[g_tx_head] = byte;
    g_tx_head = next;
    return true;
}

void uart0_enable_rx() noexcept {
    USART1_CR1 |= USART_CR1_RE;
}

void uart0_tx_poll(uint16_t max_bytes) noexcept {
    for (uint16_t i = 0u; i < max_bytes && g_tx_head != g_tx_tail; ++i) {
        uint32_t timeout = 1000u;
        while (!(USART1_ISR & USART_ISR_TXE) && timeout-- != 0u) {}
        if (!(USART1_ISR & USART_ISR_TXE)) { break; }
        USART1_TDR = static_cast<uint32_t>(g_tx_buf[g_tx_tail]);
        g_tx_tail = static_cast<uint16_t>((g_tx_tail + 1u) & kTxBufMask);
    }
}

void uart0_tx_poll_nb(uint16_t max_bytes) noexcept {
    // Variante não-bloqueante: escreve só enquanto o TX FIFO aceita
    // (TXFNF, mesmo bit de TXE) — nunca espera. Com FIFO de 8 entradas,
    // cada chamada enche até 8 bytes instantaneamente.
    for (uint16_t i = 0u; i < max_bytes && g_tx_head != g_tx_tail; ++i) {
        if (!(USART1_ISR & USART_ISR_TXE)) { return; }
        USART1_TDR = static_cast<uint32_t>(g_tx_buf[g_tx_tail]);
        g_tx_tail = static_cast<uint16_t>((g_tx_tail + 1u) & kTxBufMask);
    }
}

uint16_t uart0_tx_free() noexcept {
    return static_cast<uint16_t>((kTxBufSize - 1u) -
                                 ((g_tx_head - g_tx_tail) & kTxBufMask));
}

} // namespace ems::hal

#else  // EMS_HOST_TEST ─────────────────────────────────────────────────────

#include "hal/uart.h"
#include <cstring>
namespace ems::hal {
static uint8_t g_tx_buf[256] = {};
static uint8_t g_rx_buf_test[256] = {};
static uint16_t g_tx_len = 0u, g_rx_len = 0u, g_rx_pos = 0u;
static uint32_t g_baud = 0u;

void uart0_init(uint32_t baud) noexcept { g_baud = baud; }
void uart0_poll_rx(uint16_t) noexcept { }
void uart0_enable_rx() noexcept { }
bool uart0_tx_ready() noexcept { return true; }
bool uart0_tx_byte(uint8_t b) noexcept {
    if (g_tx_len < 256u) { g_tx_buf[g_tx_len++] = b; }
    return true;
}
bool uart0_rx_available() noexcept { return g_rx_pos < g_rx_len; }
bool uart0_rx_pop(uint8_t& byte) noexcept {
    if (g_rx_pos >= g_rx_len) { return false; }
    byte = g_rx_buf_test[g_rx_pos++];
    return true;
}
bool uart0_tx_push(uint8_t b) noexcept {
    if (g_tx_len < 256u) { g_tx_buf[g_tx_len++] = b; return true; }
    return false;
}
void uart0_tx_poll(uint16_t) noexcept {}
void uart0_tx_poll_nb(uint16_t) noexcept {}
uint16_t uart0_tx_free() noexcept { return static_cast<uint16_t>(256u - g_tx_len); }
// Test helpers (usados em test/hal/test_uart)
void uart_test_reset() noexcept { g_tx_len = g_rx_len = g_rx_pos = 0u; }
void uart_test_inject_rx(const uint8_t* data, uint16_t len) noexcept {
    uint16_t n = (len < 256u) ? len : 256u;
    std::memcpy(g_rx_buf_test, data, n);
    g_rx_len = n; g_rx_pos = 0u;
}
uint16_t uart_test_tx_len() noexcept { return g_tx_len; }
const uint8_t* uart_test_tx_buf() noexcept { return g_tx_buf; }
} // namespace ems::hal

#endif  // EMS_HOST_TEST
