#include "engine/map_window.h"
#include "drv/sensors.h"
#include "engine/calibration.h"
#include "engine/engine_config.h"
#include "hal/critical_section.h"

namespace ems::engine {

namespace {

constexpr uint8_t  kSlots        = ems::engine::cfg::kCylinderCount;
constexpr uint16_t kCycleDeg     = 720u;
constexpr uint16_t kSlotSpanDeg  = kCycleDeg / kSlots;   // 180° em 4 cilindros
constexpr uint16_t kDegPerTooth  = 6u;
constexpr uint8_t  kAllSlotsMask = static_cast<uint8_t>((1u << kSlots) - 1u);
// Uma janela que abre depois de 3 dentes (18°: o gap do 60-2 come 2) do início abriu no meio.
constexpr uint16_t kPartialOpenDeg = 3u * kDegPerTooth;

// Acumulador da janela activa (uma de cada vez — as janelas não se sobrepõem).
uint32_t g_acc = 0u;
uint16_t g_cnt = 0u;
int8_t   g_active_slot = -1;  // -1 = nenhuma janela aberta
bool     g_active_partial = false;   // aberta no meio (re-sync): média parcial, descartada

uint16_t g_slot_bar_x1000[kSlots] = {};
// EMA do desvio ×8 (guardado com 3 bits fraccionários p/ não morrer truncado).
int32_t  g_balance_x8[kSlots] = {};
uint8_t  g_fresh_mask = 0u;   // bit k = slot k fechado neste ciclo
uint32_t g_cycles = 0u;
uint16_t g_latest_bar_x1000 = 0u;   // média da última janela fechada (qualquer slot)

void close_active_window() noexcept {
    if (g_active_slot < 0) {
        return;
    }
    const uint8_t slot = static_cast<uint8_t>(g_active_slot);
    g_active_slot = -1;
    if (g_cnt == 0u || g_active_partial) {
        return;   // janela aberta no meio depois de um re-sync: amostras da pior fase, não vale como janela
    }
    g_slot_bar_x1000[slot] = static_cast<uint16_t>(g_acc / g_cnt);
    g_latest_bar_x1000 = g_slot_bar_x1000[slot];
    g_fresh_mask = static_cast<uint8_t>(g_fresh_mask | (1u << slot));
    if (g_fresh_mask != kAllSlotsMask) {
        return;
    }
    // Ciclo completo: média dos 4 e EMA do desvio por slot.
    g_fresh_mask = 0u;
    ++g_cycles;
    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < kSlots; ++i) {
        sum += g_slot_bar_x1000[i];
    }
    const int32_t mean = static_cast<int32_t>(sum / kSlots);
    for (uint8_t i = 0u; i < kSlots; ++i) {
        const int32_t dev = static_cast<int32_t>(g_slot_bar_x1000[i]) - mean;
        // EMA α=1/8 sobre valor ×8: bal += (dev·8 − bal)/8
        g_balance_x8[i] += ((dev * 8) - g_balance_x8[i]) / 8;
    }
}

}  // namespace

void map_window_on_tooth(const ems::drv::CkpSnapshot& snap,
                         uint16_t map_bar_x1000) noexcept {
    if (map_window_enable == 0u) {
        return;
    }
    // Atribuição 720° exige sync pleno + fase de came confirmada.
    // Sem isso a média deixa de ser viva: zera cycles (e slots) para o
    // caller (map_window_use_for_fuel) não servir MAP de pré-dropout no
    // primeiro tick após o re-sync.
    if (snap.state != ems::drv::SyncState::FULL_SYNC || snap.cmp_confirms < 2u) {
        map_window_reset();
        return;
    }
    // Ângulo do dente no referencial do gatilho → referencial do motor, o mesmo do escalonador
    // (ecu_sched_angle.cpp: ângulo de motor = ângulo do gatilho + trigger_tooth0_engine_deg).
    const uint16_t deg_t = static_cast<uint16_t>(
        snap.tooth_index * kDegPerTooth + (snap.phase_A ? 0u : 360u));
    const uint16_t eng = static_cast<uint16_t>(
        (deg_t + ems::engine::cfg::g_eng_cfg.trigger_tooth0_engine_deg) % kCycleDeg);
    // A janela da posição p na ordem de disparo abre no TDC de admissão do cilindro dela
    // (cyl_tdc_deg = p·180°, admissão 360° depois) mais o deslocamento calibrável
    // (0-179°; o slot vira o cilindro físico via kFiringOrder).
    const uint16_t shift = static_cast<uint16_t>(map_window_open_deg % kSlotSpanDeg);
    const uint16_t base = static_cast<uint16_t>((360u + shift) % kCycleDeg);
    const uint16_t rel = static_cast<uint16_t>((eng + kCycleDeg - base) % kCycleDeg);
    const uint8_t  slot = ems::engine::cfg::kFiringOrder[rel / kSlotSpanDeg];
    const uint16_t off  = static_cast<uint16_t>(rel % kSlotSpanDeg);
    if (off < map_window_len_deg) {
        if (g_active_slot != static_cast<int8_t>(slot)) {
            // Fecha a anterior (janelas adjacentes com len=180) e abre esta.
            close_active_window();
            g_active_slot = static_cast<int8_t>(slot);
            g_active_partial = (off >= kPartialOpenDeg);
            g_acc = 0u;
            g_cnt = 0u;
        }
        g_acc += map_bar_x1000;
        ++g_cnt;
    } else {
        close_active_window();
    }
}

uint16_t map_window_slot_bar_x1000(uint8_t slot) noexcept {
    return (slot < kSlots) ? g_slot_bar_x1000[slot] : 0u;
}

int16_t map_window_balance_x1000(uint8_t slot) noexcept {
    if (slot >= kSlots) {
        return 0;
    }
    const int32_t v = g_balance_x8[slot] / 8;
    return static_cast<int16_t>(v < -32768 ? -32768 : (v > 32767 ? 32767 : v));
}

uint32_t map_window_cycles() noexcept {
    return g_cycles;
}

uint16_t map_window_latest_bar_x1000() noexcept {
    return g_latest_bar_x1000;
}

uint16_t map_window_mean_bar_x1000() noexcept {
    // P3: lê os slots sob secção crítica — o ISR fecha janelas concorrentemente; sem
    // proteção a soma misturava dois ciclos. (Diagnóstico; o fuel usa latest, atómico.)
    ems::hal::CriticalSectionGuard guard;
    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < kSlots; ++i) {
        sum += g_slot_bar_x1000[i];
    }
    return static_cast<uint16_t>(sum / kSlots);
}

void map_window_reset() noexcept {
    g_acc = 0u;
    g_cnt = 0u;
    g_active_slot = -1;
    g_active_partial = false;
    g_fresh_mask = 0u;
    g_cycles = 0u;
    g_latest_bar_x1000 = 0u;
    for (uint8_t i = 0u; i < kSlots; ++i) {
        g_slot_bar_x1000[i] = 0u;
        g_balance_x8[i] = 0;
    }
}

}  // namespace ems::engine

// Ganchos do DRV (drv/sensors.h): janela angular de MAP.
namespace ems::drv {
bool sensors_hook_map_window_enabled() noexcept { return ems::engine::map_window_enable != 0u; }
void sensors_hook_map_window_sample(const CkpSnapshot& snap, uint16_t map_bar_x1000) noexcept {
    ems::engine::map_window_on_tooth(snap, map_bar_x1000);
}
}  // namespace ems::drv
