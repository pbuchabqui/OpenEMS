/**
 * @file hal/stm32h562/can.cpp
 * @brief FDCAN1 — CAN 2.0B Classic a 500 kbps para STM32H562RGT6
 *        Substitui hal/can.cpp da versão STM32.
 *
 * Configuração de bit timing para 500 kbps com clock FDCAN = 62.5 MHz:
 *   Prescaler (NBRP+1) = 5 → Tq clock = 62.5 MHz / 5 = 12.5 MHz
 *   Tq = 80 ns
 *   NTSEG1 = 10 → 11 Tq (propagation + phase seg 1)
 *   NTSEG2 = 3  → 4 Tq  (phase seg 2)
 *   NSJW   = 3  → 4 Tq  (resync jump width)
 *   Bit time = 1 + 11 + 4 = 16 Tq → 16 × 80 ns = 1280 ns → 781 kbps
 *
 *   Ajuste para 500 kbps exato:
 *   NBRP+1 = 8 → Tq = 62.5 MHz / 8 = 7.8125 MHz → 128 ns/Tq
 *   NTSEG1 = 12 (13 Tq) + NTSEG2 = 3 (4 Tq) + 1 = 18 Tq
 *   500 kbps: 1/(18 × 128 ns) = 434 kbps — próximo mas não exato
 *
 *   Opção final para 500 kbps exato com 62.5 MHz:
 *   NBRP+1 = 5, NTSEG1 = 14, NTSEG2 = 5, Total = 20 Tq
 *   Tq = 80 ns, bit time = 20 × 80 ns = 1600 ns → 625 kbps
 *
 *   Para 500 kbps exato: NBRP+1 = 5, total Tq = 25
 *   NTSEG1 = 18, NTSEG2 = 6: 25 × 80 ns = 2000 ns → 500 kbps ✓
 *
 * Pinos: PB8 (FDCAN1_RX), PB9 (FDCAN1_TX) — AF9
 * (PA11/PA12 reservados para USB CDC; ignição usa TIM8 em PC6-PC9)
 *
 * Message RAM (FDCAN_SRAM @ 0x4000AC00): layout FIXO no H5 (igual ao G4; conferido com
 * stm32h5xx_hal_fdcan.c, SRAMCAN_*). Elementos de RX/TX têm 18 palavras (72 bytes).
 *   0x000: 28 filtros standard × 4 B
 *   0x070:  8 filtros estendidos × 8 B
 *   0x0B0: RX FIFO0, 3 elementos × 72 B
 *   0x188: RX FIFO1, 3 elementos × 72 B
 *   0x260: TX event FIFO, 3 × 8 B
 *   0x278: TX FIFO/queue, 3 elementos × 72 B   (fim em 0x350)
 */

#ifndef EMS_HOST_TEST

#include "hal/can.h"
#include "hal/regs.h"

// ── Message RAM layout ────────────────────────────────────────────────────────
// Endereços offset dentro do FDCAN_SRAM (0x4000AC00)
static constexpr uint32_t kSramStdFilters = 0x000u;  // 28 filtros × 4 bytes
static constexpr uint32_t kSramRxFifo0    = 0x0B0u;  // 3 elem × 72 bytes
static constexpr uint32_t kSramTxBuf      = 0x278u;  // 3 elem × 72 bytes
static constexpr uint32_t kSramSizeBytes  = 0x350u;

// Elemento de RX/TX: 2 palavras de cabeçalho + 16 de dados (CAN FD) = 18 palavras, fixo.
static constexpr uint32_t kElemSizeWords = 18u;

// Inline: acesso a palavra na Message RAM
static inline volatile uint32_t& sram_word(uint32_t offset_bytes) noexcept {
    return *reinterpret_cast<volatile uint32_t*>(FDCAN_SRAM + offset_bytes);
}

namespace ems::hal {

// ── RX FIFO circular (software) ──────────────────────────────────────────────
// Poll-based: can0_rx_pop() é chamado do loop principal (não IRQ-driven)
static uint32_t g_can_init_faults = 0u;
static uint32_t g_can_rx_lost = 0u;   // HAL-3: frames perdidos por overrun do RX FIFO0

// ── Inicialização ─────────────────────────────────────────────────────────────

void can0_init() noexcept {
    // ── 1. Habilitar clock FDCAN1 ────────────────────────────────────────
    RCC_APB1LENR |= RCC_APB1LENR_FDCAN1EN;

    // ── 2. Configurar pinos PB8 (RX) e PB9 (TX) — AF9 ───────────────────
    // PA11/PA12 ficam reservados para USB CDC; FDCAN1 em PB8/PB9
    gpio_set_af(&GPIOB_MODER, &GPIOB_AFRL, &GPIOB_AFRH, &GPIOB_OSPEEDR, 8u, GPIO_AF9);
    gpio_set_af(&GPIOB_MODER, &GPIOB_AFRL, &GPIOB_AFRH, &GPIOB_OSPEEDR, 9u, GPIO_AF9);

    // ── 3. Entrar em modo de inicialização ───────────────────────────────
    FDCAN1_CCCR |= FDCAN_CCCR_INIT;
    {
        constexpr uint32_t kTimeout = 30000u;
        for (uint32_t n = kTimeout; n > 0u; --n) {
            if (FDCAN1_CCCR & FDCAN_CCCR_INIT) { break; }
        }
        if ((FDCAN1_CCCR & FDCAN_CCCR_INIT) == 0u) { ++g_can_init_faults; }
    }
    FDCAN1_CCCR |= FDCAN_CCCR_CCE;   // habilita configuração

    // Kernel clock = PLL1Q = 500 MHz / 8 (system.cpp); NBRP+1=5, 1+18+6 = 25 Tq por bit.
    static_assert(62500000u / 5u / 25u == 500000u, "NBTP: 500 kbps a 62,5 MHz");

    // ── 4. Bit timing 500 kbps a 62.5 MHz ────────────────────────────────
    // NBRP+1=5, Tq=80ns, NTSEG1=17 (18 Tq), NTSEG2=5 (6 Tq) → 25 Tq → 500 kbps
    // Bit time = 1(sync) + 18(TSEG1) + 6(TSEG2) = 25 Tq × 80 ns = 2000 ns → 500 kbps ✓
    // Sample point = (1+18)/25 = 76% (dentro do range CAN spec 75–87.5%)
    // FDCAN_NBTP: NSJW[6:0] @ [31:25], NBRP[8:0] @ [24:16], NTSEG1[7:0] @ [15:8], NTSEG2[6:0] @ [6:0]
    FDCAN1_NBTP = ((4u  & 0x7Fu) << 25)   // NSJW = 4 (SJW = 4 Tq)
               | ((4u  & 0x1FFu) << 16)   // NBRP = 4 (prescaler = NBRP+1 = 5)
               | ((17u & 0xFFu)  << 8)    // NTSEG1 = 17 (TSEG1 = 18 Tq) → 500 kbps
               | ((5u  & 0x7Fu)  << 0);   // NTSEG2 = 5 (Phase_Seg2 = 6 Tq)

    // ── 5. Configurar Message RAM ─────────────────────────────────────────
    // Limpar área de Message RAM
    for (uint32_t i = 0u; i < (kSramSizeBytes / 4u); ++i) {
        sram_word(i * 4u) = 0u;
    }

    // Std ID Filter: aceitar 0x180 (WBO2 RX) — passar para RX FIFO0
    // Elemento de filtro padrão: [31:30]=SFT, [29:27]=SFEC, [26:16]=SFID1, [10:0]=SFID2
    // Tipo 010 = Classic filter, SFID1=ID, SFID2=ID (exact match)
    sram_word(kSramStdFilters + 0u) =
        (0x2u << 30)       // SFT = 010 (classic filter)
      | (0x1u << 27)       // SFEC = 001 (store in RX FIFO0 on match)
      | (0x180u << 16)     // SFID1 = 0x180
      | (0x180u << 0);     // SFID2 = 0x180

    // Global filter: 1 filtro standard; frames não casados continuam aceitos em FIFO0
    // (ANFS = 00), o que os sinais configuráveis do can_rx_map exigem.
    FDCAN1_RXGFC = (1u << 16);  // LSS = 1, LSE = 0, ANFS/ANFE = accept FIFO0

    // RX FIFO0 e TX: endereço e tamanho são fixos no H5 (não há RXF0C; TXBC só tem TFQM).
    FDCAN1_TXBC = 0u;           // TFQM = 0: TX em modo FIFO

    // ── 6. Sair do modo de inicialização ─────────────────────────────────
    // HAL-4: o NBTP acima assume PLL1Q=62,5 MHz. Sem PLL, FDCANSEL fica no reset (HSE
    // 8 MHz) → bitrate real ~64 kbps, error frames no barramento e WBO2 nunca descodificado,
    // com o init a reportar sucesso. Valida o kernel clock antes de sair de INIT; errado →
    // conta fault e permanece em INIT (CAN inativo, seguro) em vez de transmitir à velocidade errada.
    if ((RCC_CCIPR5 & RCC_CCIPR5_FDCANSEL_MSK) != RCC_CCIPR5_FDCANSEL_PLL1Q) {
        ++g_can_init_faults;
        return;
    }
    FDCAN1_CCCR &= ~FDCAN_CCCR_CCE;
    FDCAN1_CCCR &= ~FDCAN_CCCR_INIT;
    // Aguardar sincronização no barramento
    {
        constexpr uint32_t kTimeout = 30000u;
        for (uint32_t n = kTimeout; n > 0u; --n) {
            if ((FDCAN1_CCCR & FDCAN_CCCR_INIT) == 0u) { break; }
        }
        if (FDCAN1_CCCR & FDCAN_CCCR_INIT) { ++g_can_init_faults; }
    }
}

uint32_t can0_get_init_faults() noexcept {
    return g_can_init_faults;
}

uint32_t can0_get_rx_lost() noexcept {
    return g_can_rx_lost;
}

static uint32_t g_can_recoveries = 0u;

bool can0_bus_off() noexcept {
    return (FDCAN1_PSR & FDCAN_PSR_BO) != 0u;
}

bool can0_recover() noexcept {
    if (!can0_bus_off()) { return false; }
    // Em bus-off o hardware já pôs INIT (CCE fica 0); basta limpar INIT para iniciar a recuperação.
    FDCAN1_CCCR &= ~FDCAN_CCCR_INIT;
    constexpr uint32_t kTimeout = 30000u;
    for (uint32_t n = kTimeout; n > 0u; --n) {
        if ((FDCAN1_CCCR & FDCAN_CCCR_INIT) == 0u) { break; }
    }
    ++g_can_recoveries;
    return (FDCAN1_CCCR & FDCAN_CCCR_INIT) == 0u;
}

uint32_t can0_get_recoveries() noexcept {
    return g_can_recoveries;
}

// ── Transmissão ───────────────────────────────────────────────────────────────

bool can0_tx(const CanFrame& frame) noexcept {
    // Controlador em INIT (init falhou ou bus-off): o TXBAR seria ignorado, então recusa em vez
    // de devolver true para um frame que nunca sai.
    if (FDCAN1_CCCR & FDCAN_CCCR_INIT) {
        return false;
    }
    // Um frame por vez: recusa enquanto houver qualquer requisição pendente.
    if ((FDCAN1_TXBRP & 0x7u) != 0u) {
        return false;
    }

    // TX em modo FIFO: o elemento a preencher é o do put index (TXFQS.TFQPI, bits 17:16), que
    // avança a cada envio. Escrever sempre no elemento 0 quebrava a ordem do FIFO.
    const uint32_t put_idx = (FDCAN1_TXFQS >> 16) & 0x3u;
    if (put_idx > 2u) {
        return false;
    }
    const uint32_t tx_addr = kSramTxBuf + put_idx * (kElemSizeWords * 4u);

    // Word 0: ID + flags
    // Bit 30 = XTD (0=std 11-bit), Bit 29 = RTR, Bits [28:18] = ID[10:0]
    const uint32_t id_shifted = (frame.id & 0x7FFu) << 18;
    sram_word(tx_addr + 0u) = id_shifted;

    // Word 1: DLC + BRS/FDF bits (CAN classic: BRS=0, FDF=0)
    const uint8_t dlc = (frame.dlc > 8u) ? 8u : frame.dlc;
    sram_word(tx_addr + 4u) = (static_cast<uint32_t>(dlc) << 16);

    // Words 2-3: data (8 bytes = 2 words)
    uint32_t d0 = 0u, d1 = 0u;
    if (dlc >= 1u) { d0 |= static_cast<uint32_t>(frame.data[0]) << 0; }
    if (dlc >= 2u) { d0 |= static_cast<uint32_t>(frame.data[1]) << 8; }
    if (dlc >= 3u) { d0 |= static_cast<uint32_t>(frame.data[2]) << 16; }
    if (dlc >= 4u) { d0 |= static_cast<uint32_t>(frame.data[3]) << 24; }
    if (dlc >= 5u) { d1 |= static_cast<uint32_t>(frame.data[4]) << 0; }
    if (dlc >= 6u) { d1 |= static_cast<uint32_t>(frame.data[5]) << 8; }
    if (dlc >= 7u) { d1 |= static_cast<uint32_t>(frame.data[6]) << 16; }
    if (dlc >= 8u) { d1 |= static_cast<uint32_t>(frame.data[7]) << 24; }
    sram_word(tx_addr + 8u)  = d0;
    sram_word(tx_addr + 12u) = d1;

    // Solicitar transmissão do elemento preenchido
    FDCAN1_TXBAR = (1u << put_idx);
    return true;
}

// ── Recepção ──────────────────────────────────────────────────────────────────

bool can0_rx_pop(CanFrame& out) noexcept {
    // 1. Verificar se há mensagem no RX FIFO0
    const uint32_t fqs = FDCAN1_RXF0S;
    // HAL-3: RF0L = mensagem perdida por FIFO0 cheio (loop bloqueado >~750 us, p.ex.
    // erase/program de flash). Flag em FDCAN_IR (bit 2, write-1-to-clear); em RXF0S o
    // RF0L (bit 25) e so leitura. Escrita direta (nunca |=): IR e W1C, RMW limparia
    // tambem RF0N/RF0F pendentes.
    if ((FDCAN1_IR & FDCAN_IR_RF0L) != 0u) {
        ++g_can_rx_lost;
        FDCAN1_IR = FDCAN_IR_RF0L;
    }
    if ((fqs & 0xFu) == 0u) {   // F0FL, bits 3:0
        return false;  // nenhum elemento disponível
    }

    // 2. Índice do próximo elemento a ler (hardware garante 0-2, mas valida defensivamente)
    const uint32_t get_idx_raw = (fqs >> 8) & 0x3u;   // F0GI, bits 9:8
    const uint32_t get_idx = (get_idx_raw < 3u) ? get_idx_raw : 0u;
    const uint32_t elem_addr = kSramRxFifo0 + get_idx * (kElemSizeWords * 4u);

    // 3. Ler dados do elemento
    const uint32_t w0 = sram_word(elem_addr + 0u);
    const uint32_t w1 = sram_word(elem_addr + 4u);
    const uint32_t d0 = sram_word(elem_addr + 8u);
    const uint32_t d1 = sram_word(elem_addr + 12u);

    // 4. Decodificar
    // w0: bit 30 = XTD (ID de 29 bits), bit 29 = RTR (frame remoto, sem dados). Antes os dois
    // eram ignorados: um frame estendido cujos bits [28:18] valiam 0x180 passava pelo ID do
    // WBO2, e um frame remoto era aceito com dados indefinidos. Frames remotos saem marcados
    // como `extended` para serem descartados pelos consumidores (que só tratam 11 bits).
    const bool xtd = ((w0 >> 30) & 1u) != 0u;
    const bool rtr = ((w0 >> 29) & 1u) != 0u;
    // P3: FDF (w1 bit 21) = frame CAN FD. O barramento é clássico; um FD com DLC>8 era
    // truncado para 8 e apresentado como clássico. Marca como extended → consumidores
    // (só 11 bits clássico) descartam.
    const bool fdf = ((w1 >> 21) & 1u) != 0u;
    out.extended = xtd || rtr || fdf;
    out.id = xtd ? (w0 & 0x1FFFFFFFu) : ((w0 >> 18) & 0x7FFu);
    const uint8_t dlc_raw = static_cast<uint8_t>((w1 >> 16) & 0xFu);
    out.dlc = (dlc_raw > 8u) ? 8u : dlc_raw;
    const uint8_t dlc = out.dlc;

    out.data[0] = static_cast<uint8_t>(d0 >> 0);
    out.data[1] = static_cast<uint8_t>(d0 >> 8);
    out.data[2] = static_cast<uint8_t>(d0 >> 16);
    out.data[3] = static_cast<uint8_t>(d0 >> 24);
    out.data[4] = static_cast<uint8_t>(d1 >> 0);
    out.data[5] = static_cast<uint8_t>(d1 >> 8);
    out.data[6] = static_cast<uint8_t>(d1 >> 16);
    out.data[7] = static_cast<uint8_t>(d1 >> 24);
    (void)dlc;

    // 5. Liberar elemento no FIFO0 (Acknowledge)
    FDCAN1_RXF0A = get_idx;

    return true;
}

} // namespace ems::hal

#else  // EMS_HOST_TEST ─────────────────────────────────────────────────────

#include "hal/can.h"
namespace ems::hal {
// Host stub: sem barramento. Modela o único buffer de TX do hardware (can0_tx recusa enquanto o
// anterior não "completou": can0_test_tx_complete()) e uma fila de RX injetável pelos testes.
namespace {
constexpr uint16_t kTxLogMax = 512u;
CanFrame g_tx_log[kTxLogMax];
uint16_t g_tx_log_n = 0u;
bool     g_tx_busy = false;
bool     g_tx_model_busy = false;     // false: aceita sempre (comportamento antigo dos testes)
bool     g_bus_off = false;
uint32_t g_recoveries = 0u;
uint32_t g_rx_lost = 0u;
CanFrame g_rx_q[16];
uint8_t  g_rx_head = 0u, g_rx_n = 0u;
}  // namespace
void can0_init() noexcept {}
uint32_t can0_get_init_faults() noexcept { return 0u; }
uint32_t can0_get_rx_lost() noexcept { return g_rx_lost; }
void can0_test_add_rx_lost(uint32_t n) noexcept { g_rx_lost += n; }
bool can0_bus_off() noexcept { return g_bus_off; }
bool can0_recover() noexcept {
    if (!g_bus_off) { return false; }
    g_bus_off = false;      // o stub volta na hora; o hardware espera 129 x 11 bits recessivos
    ++g_recoveries;
    return true;
}
uint32_t can0_get_recoveries() noexcept { return g_recoveries; }
void can0_test_set_bus_off(bool on) noexcept { g_bus_off = on; }
bool can0_tx(const CanFrame& f) noexcept {
    if (g_bus_off) { return false; }
    if (g_tx_model_busy && g_tx_busy) { return false; }
    g_tx_busy = true;
    if (g_tx_log_n < kTxLogMax) { g_tx_log[g_tx_log_n++] = f; }
    return true;
}
bool can0_rx_pop(CanFrame& out) noexcept {
    if (g_rx_n == 0u) { return false; }
    out = g_rx_q[g_rx_head];
    g_rx_head = static_cast<uint8_t>((g_rx_head + 1u) & 15u);
    --g_rx_n;
    return true;
}
void can0_test_reset() noexcept { g_rx_lost = 0u; g_bus_off = false; g_recoveries = 0u; g_tx_log_n = 0u; g_tx_busy = false; g_tx_model_busy = false; g_rx_head = g_rx_n = 0u; }
void can0_test_model_single_tx_buffer(bool on) noexcept { g_tx_model_busy = on; }
void can0_test_tx_complete() noexcept { g_tx_busy = false; }
uint16_t can0_test_tx_count() noexcept { return g_tx_log_n; }
const CanFrame& can0_test_tx_at(uint16_t i) noexcept { return g_tx_log[i]; }
void can0_test_push_rx(const CanFrame& f) noexcept {
    if (g_rx_n >= 16u) { return; }
    g_rx_q[(g_rx_head + g_rx_n) & 15u] = f;
    ++g_rx_n;
}
} // namespace ems::hal

#endif  // EMS_HOST_TEST
