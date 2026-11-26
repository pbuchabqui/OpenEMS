#include "hal/critical_section.h"
#include "engine/misfire_detect.h"
#include "engine/engine_config.h"
#include "engine/constants.h"
#include "engine/ecu_sched.h"
#include "drv/ckp.h"
#include "hal/critical_section.h"

#include <cstdint>
#include <cstring>

namespace {

using ems::drv::SyncState;

// Posição TDC de cada cilindro na roda fônica 60-2.
// Calculado via kFiringOrder em misfire_init().
struct CylTdcPos {
    uint8_t tdc_tooth;  // tooth_index do TDC (0 ou 30 para motor 4-cil / 60-2)
    bool    phase_A;    // qual revolução do ciclo de 4 tempos
};

static CylTdcPos g_cyl_tdc[ems::engine::cfg::kCylinderCount];

// Tabela pré-computada: [phase_A(0/1)][tooth_index] → cilindro (-1 = fora de janela).
// Permite saída O(1) no ISR do CKP sem varrer todos os cilindros por dente.
// IMPORTANTE: preenchida em misfire_init(), que DEVE ser chamada antes de habilitar
// o ISR do CKP — BSS é zero, e 0 é um índice de cilindro válido.
static int8_t g_tooth_to_cyl[2][ems::engine::kRealTeeth60_2];

// Acumuladores por cilindro (escritos apenas no ISR do CKP → volatile).
static volatile uint32_t g_power_sum_ns[ems::engine::cfg::kCylinderCount];
static volatile uint32_t g_pred_sum_ns[ems::engine::cfg::kCylinderCount];
static volatile uint8_t  g_power_teeth[ems::engine::cfg::kCylinderCount];
static volatile uint8_t  g_debounce[ems::engine::cfg::kCylinderCount];

// Contadores de eventos lidos pelo main loop (uint8_t = atômico em ARM Cortex-M).
static volatile uint8_t  g_event_count[ems::engine::cfg::kCylinderCount];
// Balde com vazamento (SPK-7): +kMisfireBucketInc por evento confirmado, -1 por janela
// avaliada. Conta em combustoes, nao em tempo: um evento isolado esvazia sozinho, falha
// persistente enche. DTC com nivel >= kMisfireBucketFault.
static volatile uint8_t  g_bucket[ems::engine::cfg::kCylinderCount];

// Inibe toda a detecção (ex.: durante decel cut — sem combustão é esperado).
// Escrito pelo main loop, lido na ISR do CKP (volatile bool).
static volatile bool g_all_inhibit = false;

constexpr uint8_t kN = ems::engine::cfg::kCylinderCount;

static void evaluate_window(uint8_t cyl) noexcept {
    // threshold = predicted_sum × kMisfireThresholdQ8 / 256
    const uint64_t thresh = (static_cast<uint64_t>(g_pred_sum_ns[cyl]) *
                             ems::engine::kMisfireThresholdQ8) >> 8u;
    const bool candidate = (g_power_sum_ns[cyl] > thresh);

    if (g_bucket[cyl] > 0u) { g_bucket[cyl] = static_cast<uint8_t>(g_bucket[cyl] - 1u); }
    if (candidate) {
        if (g_debounce[cyl] < ems::engine::kMisfireDebounceCycles) {
            ++g_debounce[cyl];
        }
        if (g_debounce[cyl] >= ems::engine::kMisfireDebounceCycles) {
            if (g_event_count[cyl] < 255u) { ++g_event_count[cyl]; }
            const uint16_t lvl = static_cast<uint16_t>(g_bucket[cyl]) + ems::engine::kMisfireBucketInc;
            g_bucket[cyl] = static_cast<uint8_t>((lvl > 255u) ? 255u : lvl);
            g_debounce[cyl] = 0u;
        }
    } else {
        g_debounce[cyl] = 0u;
    }
}

}  // namespace

namespace ems::engine {

void misfire_rebuild_map() noexcept {
    // Posição TDC de cada cilindro na roda 60-2, a partir do TDC do cilindro no ciclo de 720°
    // (cyl_tdc_deg, via kFiringOrder) e do ângulo do dente 0 (trigger_tooth0_engine_deg) — o
    // mesmo que o agendador usa. Antes assumia dente 0/30 fixo e atribuía a janela ao cilindro
    // errado com qualquer offset de gatilho. Com offset 0: i=0 → dente 0 fase A, i=1 → 30 A,
    // i=2 → 0 B, i=3 → 30 B (como antes).
    const uint16_t trig = ems::engine::cfg::g_eng_cfg.trigger_tooth0_engine_deg % 720u;
    ems::hal::CriticalSectionGuard guard;   // o ISR do CKP lê g_tooth_to_cyl
    for (uint8_t cyl = 0u; cyl < kN; ++cyl) {
        const uint16_t tdc = ems::engine::cfg::cyl_tdc_deg(cyl);
        const uint16_t rel = static_cast<uint16_t>((tdc + 720u - trig) % 720u);
        uint8_t tooth = static_cast<uint8_t>((rel % 360u) / 6u);
        if (tooth >= ems::engine::kRealTeeth60_2) { tooth = ems::engine::kRealTeeth60_2 - 1u; }
        g_cyl_tdc[cyl].tdc_tooth = tooth;
        g_cyl_tdc[cyl].phase_A   = (rel < 360u);
    }
    // Pré-computa mapa dente→cilindro para lookup O(1) no ISR.
    std::memset(g_tooth_to_cyl, 0xFF, sizeof(g_tooth_to_cyl));  // -1 em int8_t
    for (uint8_t c = 0u; c < kN; ++c) {
        const uint8_t phase = g_cyl_tdc[c].phase_A ? 0u : 1u;
        for (uint8_t t = 0u; t < ems::engine::kMisfireWindowTeeth; ++t) {
            // SPK-1: a janela de potência (10 dentes = 60°) pode cruzar o gap 60-2.
            // Antes, dentes ≥58 eram descartados → TDC no dente ≥49 deixava a janela
            // incompleta (g_power_teeth nunca atingia 10) e a deteção desse cilindro
            // ficava silenciosamente desativada, com g_power_sum a acumular para sempre.
            // Agora faz wrap: após o dente 57 vem o dente 0 da revolução seguinte (fase
            // oposta). O CKP publica o período do gap normalizado, pelo que a razão
            // power/pred se mantém válida através do gap.
            uint16_t abs = static_cast<uint16_t>(g_cyl_tdc[c].tdc_tooth) + t;
            uint8_t ph = phase;
            if (abs >= ems::engine::kRealTeeth60_2) {
                abs = static_cast<uint16_t>(abs - ems::engine::kRealTeeth60_2);
                ph ^= 1u;
            }
            g_tooth_to_cyl[ph][abs] = static_cast<int8_t>(c);
        }
    }
}

void misfire_init() noexcept {
    misfire_rebuild_map();
    misfire_reset();
}

void misfire_reset() noexcept {
    // P3: sob secção crítica — os acumuladores pertencem ao ISR (misfire_on_tooth);
    // reset com o motor a rodar sem proteção dava somas tornadas.
    ems::hal::CriticalSectionGuard guard;
    for (uint8_t c = 0u; c < kN; ++c) {
        g_power_sum_ns[c] = 0u;
        g_pred_sum_ns[c]  = 0u;
        g_power_teeth[c]  = 0u;
        g_debounce[c]     = 0u;
        g_event_count[c]  = 0u;
        g_bucket[c]       = 0u;
    }
}

bool misfire_fault_active(uint8_t cyl) noexcept {
    return (cyl < kN) && (g_bucket[cyl] >= ems::engine::kMisfireBucketFault);
}

uint8_t misfire_get_event_count(uint8_t cyl) noexcept {
    if (cyl >= kN) { return 0u; }
    return g_event_count[cyl];
}

void misfire_clear_events(uint8_t cyl) noexcept {
    if (cyl < kN) { g_event_count[cyl] = 0u; }
}

void misfire_set_all_inhibit(bool inhibit) noexcept {
    g_all_inhibit = inhibit;
}

}  // namespace ems::engine

// ── Hook ISR (ems::drv namespace — substitui símbolo fraco de ckp.cpp) ────────
namespace ems::drv {

void misfire_on_tooth(const CkpSnapshot& snap) noexcept {
    if (snap.state != SyncState::FULL_SYNC) { return; }
    if (snap.tooth_period_ns == 0u || snap.predicted_tooth_period_ns == 0u) { return; }
    // Cortes intencionais de combustão: não acumular → evitar DTCs falsos
    if (g_all_inhibit) { return; }

    const uint8_t ti    = static_cast<uint8_t>(snap.tooth_index & 0x3Fu);
    const uint8_t phase = snap.phase_A ? 0u : 1u;
    if (ti >= ems::engine::kRealTeeth60_2) { return; }
    const int8_t cyl_idx = g_tooth_to_cyl[phase][ti];
    if (cyl_idx < 0) { return; }
    const uint8_t c = static_cast<uint8_t>(cyl_idx);

    // Lê máscara de ignição: cilindros com DWELL inibido não têm combustão real
    const uint8_t ign_mask = static_cast<uint8_t>(::ecu_sched_get_ign_inhibit_mask());
    // SPK-2: cortes fuel-only (rev limiter hard, boost, lambda, duty) mantêm a faísca
    // mas não há combustão → desaceleração forte → falso misfire em todos os cilindros.
    // Inibir também pela máscara de injeção (reset da janela parcial, como na ignição).
    const uint8_t inj_mask = static_cast<uint8_t>(::ecu_sched_get_inj_inhibit_mask());

    // Cilindro com faísca ou combustível inibido: reseta apenas a janela parcial.
    // FIX C6: g_event_count NÃO deve ser zerado aqui. Esse contador acumula
    // eventos de janelas COMPLETAS anteriores ao corte; apagá-lo destrói
    // histórico real de misfires (ex: vela ruim antes de atingir o limitador).
    // Falsos positivos do corte estão em g_power_sum_ns (janela parcial) —
    // zerando esta janela é suficiente para evitá-los.
    if ((((ign_mask >> c) & 1u) != 0u) || (((inj_mask >> c) & 1u) != 0u)) {
        g_power_sum_ns[c] = 0u;
        g_pred_sum_ns[c]  = 0u;
        g_power_teeth[c]  = 0u;
        g_debounce[c]     = 0u;
        return;
    }

    g_power_sum_ns[c] += snap.tooth_period_ns;
    g_pred_sum_ns[c]  += snap.predicted_tooth_period_ns;
    ++g_power_teeth[c];

    if (g_power_teeth[c] >= ems::engine::kMisfireWindowTeeth) {
        evaluate_window(c);
        g_power_sum_ns[c] = 0u;
        g_pred_sum_ns[c]  = 0u;
        g_power_teeth[c]  = 0u;
    }
}

}  // namespace ems::drv
