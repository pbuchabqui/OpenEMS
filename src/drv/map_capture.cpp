#include "drv/map_capture.h"

#include <cstring>

namespace ems::drv {

namespace {

alignas(4) uint8_t g_page[kMapCapturePageBytes] = {};
volatile uint8_t g_state = static_cast<uint8_t>(MapCaptureState::IDLE);
uint16_t g_count = 0u;
uint16_t g_capacity = 0u;
uint8_t  g_next_tooth = 0u;
bool     g_next_phase_a = true;

void put_u16(uint8_t off, uint16_t v) noexcept {
    g_page[off] = static_cast<uint8_t>(v);
    g_page[off + 1u] = static_cast<uint8_t>(v >> 8u);
}

void put_u32(uint8_t off, uint32_t v) noexcept {
    for (uint8_t i = 0u; i < 4u; ++i) { g_page[off + i] = static_cast<uint8_t>(v >> (8u * i)); }
}

void set_state(MapCaptureState s) noexcept {
    g_state = static_cast<uint8_t>(s);
    g_page[1] = static_cast<uint8_t>(s);
}

void finish(MapCaptureState s) noexcept {
    put_u16(2u, g_count);
    set_state(s);
}

}  // namespace

bool map_capture_arm(uint8_t cycles, uint16_t trigger_tooth0_engine_deg) noexcept {
    if (g_state == static_cast<uint8_t>(MapCaptureState::CAPTURING)) {
        return false;
    }
    if (cycles < 1u) { cycles = 1u; }
    if (cycles > kMapCaptureMaxCycles) { cycles = kMapCaptureMaxCycles; }
    // Escreve o cabeçalho antes de publicar ARMED: a ISR só lê g_state.
    set_state(MapCaptureState::IDLE);
    std::memset(g_page, 0, kMapCaptureHeaderBytes);
    g_page[0] = 1u;
    g_capacity = static_cast<uint16_t>(cycles * kMapCaptureSamplesPerCycle);
    g_count = 0u;
    put_u16(4u, g_capacity);
    g_page[6] = cycles;
    put_u16(16u, trigger_tooth0_engine_deg);
    put_u16(18u, kMapCaptureSamplesPerCycle);
    set_state(MapCaptureState::ARMED);
    return true;
}

bool map_capture_active() noexcept {
    const uint8_t s = g_state;
    return s == static_cast<uint8_t>(MapCaptureState::ARMED) ||
           s == static_cast<uint8_t>(MapCaptureState::CAPTURING);
}

void map_capture_on_tooth(const CkpSnapshot& snap, uint16_t raw, bool adc_ok) noexcept {
    const uint8_t s = g_state;
    const bool synced = (snap.state == SyncState::FULL_SYNC) && (snap.cmp_confirms >= 2u);
    if (s == static_cast<uint8_t>(MapCaptureState::ARMED)) {
        if (!synced || !snap.phase_A || snap.tooth_index != 0u) { return; }
        put_u32(8u, snap.rpm_x10);
        g_count = 0u;
        g_next_tooth = 0u;
        g_next_phase_a = true;
        set_state(MapCaptureState::CAPTURING);
    } else if (s != static_cast<uint8_t>(MapCaptureState::CAPTURING)) {
        return;
    }
    // Sequência esperada: dentes 0..57 da fase A, depois 0..57 da B, e de novo.
    if (!synced || snap.tooth_index != g_next_tooth || snap.phase_A != g_next_phase_a) {
        finish(MapCaptureState::ABORTED);
        return;
    }
    uint8_t* p = g_page + kMapCaptureHeaderBytes + static_cast<uint32_t>(g_count) * kMapCaptureSampleBytes;
    p[0] = static_cast<uint8_t>(raw);
    p[1] = static_cast<uint8_t>(((raw >> 8u) & 0x0Fu) | (adc_ok ? 0x00u : 0x80u));
    p[2] = static_cast<uint8_t>(snap.tooth_index | (snap.phase_A ? 0x40u : 0x00u));
    ++g_count;
    put_u16(2u, g_count);
    put_u32(12u, snap.rpm_x10);
    if (g_next_tooth >= 57u) {
        g_next_tooth = 0u;
        g_next_phase_a = !g_next_phase_a;
    } else {
        ++g_next_tooth;
    }
    if (g_count >= g_capacity) {
        finish(MapCaptureState::DONE);
    }
}

MapCaptureState map_capture_state() noexcept {
    return static_cast<MapCaptureState>(g_state);
}

uint8_t* map_capture_page() noexcept {
    return g_page;
}

void map_capture_reset() noexcept {
    std::memset(g_page, 0, sizeof(g_page));
    g_state = static_cast<uint8_t>(MapCaptureState::IDLE);
    g_count = 0u;
    g_capacity = 0u;
    g_next_tooth = 0u;
    g_next_phase_a = true;
}

}  // namespace ems::drv
