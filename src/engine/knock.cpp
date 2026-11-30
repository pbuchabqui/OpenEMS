/**
 * @file engine/knock.cpp
 * @brief Knock detection via ADC (RGT6: PA5 / ADC1_INP19; VGT6: PA7 / ADC1_INP7).
 *
 * O2 sensor input foi migrado para CAN exclusivamente; o canal de knock é o do
 * hal/adc.cpp (kKnockInp): PA5 no RGT6, PA7 no VGT6 (lá o PA5 é a INJ1).
 *
 * Hardware: sensor piezo → filtro BP externo → canal de knock do ADC1.
 * Software: sample_fast_channels() chama knock_adc_update(raw) 12×/rev
 * (acumulador kFastSamplesPerRev, não a cada dente) enquanto a janela
 * estiver ativa; knock_cycle_complete() aplica retard/recovery.
 *
 * Sem periférico COMP interno (STM32H562 não o possui) — detecção 100% em
 * software a partir das amostras ADC.
 */

#include "hal/critical_section.h"
#include "engine/knock.h"
#include "drv/sensors.h"

#include <cstdint>

#include "engine/calibration.h"
#include "engine/math_utils.h"
#include "hal/board_pinout.h"
#include "hal/flash.h"

namespace {

using ems::engine::clamp_u16;

// ── Constantes do algoritmo ───────────────────────────────────────────────────
constexpr uint8_t  kDefaultEventThreshold  = 3u;    // amostras acima do threshold por janela
constexpr uint16_t kRetardStepX10          = 20u;   // +2.0 deg por knock detectado
constexpr uint16_t kRetardMaxX10           = 100u;  // 10.0 deg máximo
constexpr uint16_t kDeadSensorRetardX10    = 30u;   // 3.0 deg fixos com o sensor morto (piso)
constexpr uint16_t kRecoveryStepX10        = 1u;    // -0.1 deg por ciclo limpo
constexpr uint16_t kAdcThresholdStepDown   = 64u;   // counts: afina o limiar após detectar knock
constexpr uint16_t kAdcThresholdStepUp     = 32u;   // counts: volta ao limiar calibrado após ciclos limpos
constexpr uint8_t  kGlobalCleanRecoveryCycles = 100u;  // ciclos limpos seguidos antes de subir o limiar
constexpr uint8_t  kRecoveryDelayCycles    = 10u;   // ciclos limpos antes do recovery
constexpr uint16_t kAdcThresholdDefault    = 2048u; // 12-bit mid-range; ajustar em bancada
constexpr uint16_t kAdcThresholdMin        = 256u;  // evita falsos positivos por ruído de offset
constexpr uint16_t kAdcThresholdMax        = 4000u; // abaixo de 4095 para margem

// ── Estado ────────────────────────────────────────────────────────────────────
struct KnockState {
    uint8_t  knock_count[ems::engine::kKnockCylinders]; // amostras acima do threshold na janela atual
    uint8_t  clean_cycles[ems::engine::kKnockCylinders];
    uint8_t  event_threshold;
    uint8_t  global_clean_cycles;
    uint8_t  window_cyl;
    bool     window_active;
    uint16_t adc_threshold; // 12-bit: amostra acima disto conta como evento de knock
    uint16_t base_threshold; // calibrated threshold; adc_threshold returns to it
    // Sensor morto (FOME #578): pico-a-pico do raw por janela; um piezo vivo
    // tem sempre ruído de fundo — EMA do p2p abaixo do piso por muitas
    // janelas = sensor desligado/curto.
    uint16_t win_min;         // min do raw na janela corrente
    uint16_t win_max;         // max do raw na janela corrente
    uint16_t noise_p2p_ema;   // EMA (α=1/8) do p2p por janela
    uint16_t dead_windows;    // janelas consecutivas abaixo do piso
};

constexpr uint16_t kDeadWindowLimit = 100u;  // ~100 eventos de combustão

static KnockState g = {};

// ── Utilitários ───────────────────────────────────────────────────────────────

}  // namespace

namespace ems::engine {

volatile uint16_t knock_retard_x10[kKnockCylinders] = {};

// ── API pública ───────────────────────────────────────────────────────────────

void knock_init() noexcept {
    g = {};
    g.event_threshold = kDefaultEventThreshold;
    g.adc_threshold   = kAdcThresholdDefault;
    g.base_threshold  = kAdcThresholdDefault;

    // Init repõe sempre o retard (antes isto vinha da leitura NVM; com o gate de
    // hardware abaixo, sem HW o array ficava com lixo de testes/estado anterior).
    for (uint8_t i = 0u; i < kKnockCylinders; ++i) { knock_retard_x10[i] = 0u; }

    // SEG-7: só carrega retard persistido quando o front-end de knock existe.
    // Sem hardware não há janelas → knock_cycle_complete() nunca corre → um valor
    // legado carregado aqui ficava permanente (até 10°) sem recuperação. Com
    // EMS_KNOCK_HW_PRESENT=0 (default, DNP) o retard arranca sempre a 0.
#if EMS_KNOCK_HW_PRESENT
    // Carrega retard persistido do NVM (rpm_i=0, load_i=cyl, 4 células)
    for (uint8_t i = 0u; i < kKnockCylinders; ++i) {
        const int8_t stored = ems::hal::nvm_read_knock(0u, i);
        knock_retard_x10[i] = (stored > 0)
            ? clamp_u16(static_cast<uint16_t>(stored), 0u, kRetardMaxX10)
            : 0u;
    }
#endif
    // The ADC threshold is calibration, not adaptive state: it is not
    // persisted (older firmware stored a value that drifted to the maximum).
}

void knock_save_to_nvm() noexcept {
    for (uint8_t i = 0u; i < kKnockCylinders; ++i) {
        const int8_t val = static_cast<int8_t>(
            knock_retard_x10[i] > 127u ? 127u : knock_retard_x10[i]);
        ems::hal::nvm_write_knock(0u, i, val);
    }
}

void knock_set_event_threshold(uint8_t threshold) noexcept {
    if (threshold == 0u) { threshold = 1u; }   // 0 contaria toda janela como knock (SPK-3)
    // SPK: uma janela de 180° tem ~6–12 amostras; threshold acima disso nunca dispararia
    // (255 desligava a deteção em silêncio). Limita a um máximo são.
    if (threshold > 16u) { threshold = 16u; }
    g.event_threshold = threshold;
}

void knock_set_adc_threshold(uint16_t threshold) noexcept {
    g.adc_threshold = clamp_u16(threshold, kAdcThresholdMin, kAdcThresholdMax);
    g.base_threshold = g.adc_threshold;
}

uint16_t knock_get_adc_threshold() noexcept {
    return g.adc_threshold;
}

void knock_window_open(uint8_t cyl) noexcept {
    g.window_cyl    = static_cast<uint8_t>(cyl & 0x3u);
    g.window_active = true;
    // Reset counter for this cylinder so we start clean each window
    g.knock_count[g.window_cyl] = 0u;
    g.win_min = 0xFFFFu;
    g.win_max = 0u;
}

void knock_window_close(uint8_t cyl) noexcept {
    if ((g.window_cyl == static_cast<uint8_t>(cyl & 0x3u)) && g.window_active) {
        g.window_active = false;
    }
}

void knock_adc_update(uint16_t raw) noexcept {
    // Called from sample_fast_channels() (CKP tooth ISR), 12×/rev (not every tooth), while
    // window is active. Counts samples that exceed the detection threshold.
    if (!g.window_active) { return; }
    if (raw < g.win_min) { g.win_min = raw; }
    if (raw > g.win_max) { g.win_max = raw; }
    if (raw > g.adc_threshold) {
        const uint8_t c = g.window_cyl;
        if (g.knock_count[c] < 255u) {
            ++g.knock_count[c];
        }
    }
}

void knock_cycle_complete(uint8_t cyl) noexcept {
    const uint8_t c = static_cast<uint8_t>(cyl & 0x3u);

    // Read and zero atomically — knock_adc_update() can run from CKP ISR
    // concurrently; CPSID prevents a torn read/zero on non-atomic uint8_t.
    ems::hal::critical_enter();
    const uint8_t count = g.knock_count[c];
    g.knock_count[c] = 0u;
    ems::hal::critical_exit();

    // Sensor morto: avalia o p2p da janela que fechou (só se houve amostras;
    // sentinela reposta para não reavaliar a mesma janela).
    if (ems::engine::knock_dead_min_p2p != 0u && g.win_min <= g.win_max) {
        const uint16_t p2p = static_cast<uint16_t>(g.win_max - g.win_min);
        // Divisão arredondada (não truncada): truncando para zero a EMA parava até 7 contagens
        // abaixo do p2p real e um sensor vivo perto do limite acabava declarado morto.
        const int32_t diff = static_cast<int32_t>(p2p) - static_cast<int32_t>(g.noise_p2p_ema);
        g.noise_p2p_ema = static_cast<uint16_t>(
            static_cast<int32_t>(g.noise_p2p_ema) + (diff + (diff >= 0 ? 4 : -4)) / 8);
        if (g.noise_p2p_ema < ems::engine::knock_dead_min_p2p) {
            if (g.dead_windows < 0xFFFFu) { ++g.dead_windows; }
        } else {
            g.dead_windows = 0u;
        }
        g.win_min = 0xFFFFu;
        g.win_max = 0u;
    }

    // SPK-4: sensor morto (p2p≈0, p.ex. piezo em curto para a rail) não é knock real.
    // Congela retard e adaptação de limiar — antes o raw constante > threshold contava
    // como knock em todas as janelas → learned ratchet até 10° permanentes, sem auto-cura
    // (o piso de 3° só se aplica a learned<30). O retardo fica no valor anterior à falha;
    // quando o sensor recupera (dead_windows zera), a operação normal retoma.
    if (knock_sensor_dead()) {
        return;
    }

    // SPK-3: >= (não >). O threshold default 3 significa "3 amostras acima do limiar
    // por janela"; com > eram precisas 4 → bursts curtos de knock a alto RPM passavam
    // despercebidos exatamente onde o dano ocorre.
    if (count >= g.event_threshold) {
        // Knock detected: add retard, reset clean cycle counter
        const uint16_t next = static_cast<uint16_t>(knock_retard_x10[c] + kRetardStepX10);
        knock_retard_x10[c]  = clamp_u16(next, 0u, kRetardMaxX10);
        g.clean_cycles[c]    = 0u;
        g.global_clean_cycles = 0u;

        // Slightly lower threshold to stay sensitive during knock conditions
        if (g.adc_threshold > kAdcThresholdMin + kAdcThresholdStepDown) {
            g.adc_threshold = static_cast<uint16_t>(g.adc_threshold - kAdcThresholdStepDown);
        }
    } else {
        // Clean cycle: accumulate toward recovery
        if (g.clean_cycles[c] < 255u) { ++g.clean_cycles[c]; }

        if ((g.clean_cycles[c] >= kRecoveryDelayCycles) &&
            (knock_retard_x10[c] >= kRecoveryStepX10)) {
            knock_retard_x10[c] = static_cast<uint16_t>(
                knock_retard_x10[c] - kRecoveryStepX10);
        }

        if (g.global_clean_cycles < 255u) { ++g.global_clean_cycles; }
        if (g.global_clean_cycles >= kGlobalCleanRecoveryCycles) {
            // After a knock episode lowered it, step back toward the
            // calibrated threshold — never above it (detection must not
            // silently turn itself off during long clean running).
            if (g.adc_threshold < g.base_threshold) {
                const uint16_t up = static_cast<uint16_t>(g.adc_threshold + kAdcThresholdStepUp);
                g.adc_threshold = (up > g.base_threshold) ? g.base_threshold : up;
            }
            g.global_clean_cycles = 0u;
        }
    }
}

void knock_window_cycle_end() noexcept {
    if (g.window_active) {
        g.window_active = false;
        knock_cycle_complete(g.window_cyl);
    }
}

bool knock_window_open_for(uint8_t cyl) noexcept {
    return g.window_active && (g.window_cyl == static_cast<uint8_t>(cyl & 0x3u));
}

void knock_window_cycle_end_if_cyl_mask(uint8_t cyl_mask) noexcept {
    if (g.window_active &&
        ((static_cast<uint8_t>(1u << g.window_cyl) & cyl_mask) != 0u)) {
        knock_window_cycle_end();
    }
}

bool knock_sensor_dead() noexcept {
    return (ems::engine::knock_dead_min_p2p != 0u) &&
           (g.dead_windows >= kDeadWindowLimit);
}

uint16_t knock_get_retard_x10(uint8_t cyl) noexcept {
    const uint16_t learned = knock_retard_x10[static_cast<uint8_t>(cyl & 0x3u)];
    // Sensor morto: sem detecção real, o retardo aprendido decairia a 0. Piso fixo de 3,0°.
    if (knock_sensor_dead() && learned < kDeadSensorRetardX10) { return kDeadSensorRetardX10; }
    return learned;
}

#if defined(EMS_HOST_TEST)
uint8_t knock_test_get_knock_count(uint8_t cyl) noexcept {
    return g.knock_count[static_cast<uint8_t>(cyl & 0x3u)];
}
bool knock_test_window_active() noexcept { return g.window_active; }
uint8_t knock_test_window_cyl() noexcept { return g.window_cyl; }
void knock_test_set_adc_raw(uint16_t raw) noexcept { knock_adc_update(raw); }
uint16_t knock_test_get_noise_p2p_ema() noexcept { return g.noise_p2p_ema; }
#endif

}  // namespace ems::engine

// Gancho do DRV (drv/sensors.h): encaminha a amostra do ADC de knock ao ENGINE.
namespace ems::drv {
void sensors_hook_knock_sample(uint16_t raw) noexcept { ems::engine::knock_adc_update(raw); }
}  // namespace ems::drv
