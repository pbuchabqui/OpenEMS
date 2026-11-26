#include "test/harness.h"
#include "test/fixtures.h"
#include "test/ui_helpers.h"

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>

#include "engine/etb_control.h"
#include "hal/etb_driver.h"
#include "engine/torque_manager.h"
#include "engine/calibration.h"
#include "app/can_rx_map.h"
#include "hal/adc.h"
#include "hal/system.h"
#include "drv/ckp.h"
#include "drv/sensors.h"
#include "engine/fuel_calc.h"
#include "engine/ign_calc.h"
#include "engine/auxiliaries.h"
#include "engine/knock.h"
#include "engine/table3d.h"
#include "engine/ecu_sched.h"
#include "engine/quick_crank.h"
#include "engine/transient_fuel.h"
#include "engine/map_estimator.h"
#include "engine/misfire_detect.h"
#include "engine/diagnostic_manager.h"
#include "engine/xtau_autocalib.h"
#include "engine/output_test.h"
#include "engine/engine_config.h"
#include "hal/timer.h"
#include "hal/flash.h"
#include "app/ui_protocol.h"
#include "app/status_bits.h"
#include "hal/crc32.h"

namespace ems::engine {
    int16_t etb_get_idle_spark_trim() noexcept;
}

extern volatile uint32_t ems_test_tim5_ccr1;
extern volatile uint32_t ems_test_tim5_ccr2;
extern volatile uint32_t ems_test_tim5_cnt;
extern volatile uint32_t ems_test_cam_gpio_idr;

using namespace ems::drv;
using namespace ems::engine;
using namespace ems::app;
using namespace ems::hal;

// Alias used by seed tests (same as normal tooth period)
static constexpr uint32_t kCrankPeriod = 100000u;  // rpm_x10 = 6250 < 7000 (cranking)

void test_ckp_rpm_math(void) {
    section("ckp: rpm_x10 from period_ns");
    CHECK_EQ(ckp_test_rpm_x10_from_period_ns(160000u),  62500u, "160000 ns → 6250.0 RPM");
    CHECK_EQ(ckp_test_rpm_x10_from_period_ns(1250000u),  8000u, "1250000 ns → 800.0 RPM");
    CHECK_EQ(ckp_test_rpm_x10_from_period_ns(0u),            0u, "period=0 → rpm=0 (safe)");
}

void test_ckp_initial_state(void) {
    section("ckp: initial state after reset");
    ckp_test_reset(); g_ckp_cap = 0u;
    const CkpSnapshot s = ckp_snapshot();
    CHECK_EQ(static_cast<uint8_t>(s.state), static_cast<uint8_t>(SyncState::WAIT_GAP), "state=WAIT_GAP");
    CHECK_EQ(s.rpm_x10, 0u,    "rpm=0");
    CHECK_EQ(s.tooth_index, 0u, "tooth_index=0");
}

void test_ckp_half_sync(void) {
    section("ckp: WAIT_GAP → HALF_SYNC on first valid gap");
    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    const CkpSnapshot s = ckp_snapshot();
    CHECK_EQ(static_cast<uint8_t>(s.state), static_cast<uint8_t>(SyncState::HALF_SYNC), "HALF_SYNC");
    CHECK_TRUE(s.rpm_x10 > 0u, "rpm > 0 in HALF_SYNC");
}

void test_ckp_full_sync(void) {
    section("ckp: HALF_SYNC → FULL_SYNC on second valid gap");
    ckp_reach_full_sync();
    const CkpSnapshot s = ckp_snapshot();
    CHECK_EQ(static_cast<uint8_t>(s.state), static_cast<uint8_t>(SyncState::FULL_SYNC), "FULL_SYNC");
    CHECK_EQ(s.tooth_index, 0u, "tooth_index=0 at gap");
    CHECK_NEAR(static_cast<float>(s.rpm_x10), 62500.0f, 500.0f, "rpm ≈ 62500");
}

void test_ckp_tooth_index_increments(void) {
    section("ckp: tooth_index increments in FULL_SYNC");
    ckp_reach_full_sync();
    for (uint32_t i = 0; i < 5u; ++i) { ckp_fire(kNormalPeriod); }
    CHECK_EQ(ckp_snapshot().tooth_index, 5u, "tooth_index=5 after 5 teeth");
}

void test_ckp_instant_rpm_360(void) {
    section("ckp: instant RPM volta-a-volta (mesmo dente, 360°)");
    ckp_test_reset();
    CHECK_EQ(ckp_instant_rpm_x10(), 0u, "sem bordas: instant rpm = 0");

    ckp_reach_full_sync();
    // Duas voltas completas de roda 60-2 (57 normais + gap 3×):
    // o mesmo slot de dente repete com espaçamento de exactamente 1 volta =
    // 57×10000 + 30000 = 600000 ticks = 60 posições × 10000.
    ckp_feed_n_then_gap(kWheelNormalTeeth, kNormalPeriod);
    ckp_feed_n_then_gap(kWheelNormalTeeth, kNormalPeriod);
    // 37.5e9 / 600000 = 62500 (rpm×10) = 60 s × 62.5 MHz / (60 × 10000)
    CHECK_EQ(ckp_instant_rpm_x10(), 62500u,
             "dt de 1 volta (600000 ticks) → 6250.0 rpm");

    // Reset limpa timestamps e medida.
    ckp_test_reset();
    CHECK_EQ(ckp_instant_rpm_x10(), 0u, "reset zera instant rpm");
}

void test_ckp_loss_of_sync_too_many_teeth(void) {
    section("ckp: LOSS_OF_SYNC when gap missed (>63 teeth)");
    ckp_reach_full_sync();
    for (uint32_t i = 0; i < 64u; ++i) { ckp_fire(kNormalPeriod); }
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC), "LOSS_OF_SYNC");
}

void test_ckp_loss_of_sync_early_gap(void) {
    section("ckp: LOSS_OF_SYNC on early gap (<55 teeth)");
    ckp_reach_full_sync();
    for (uint32_t i = 0; i < 10u; ++i) { ckp_fire(kNormalPeriod); }
    ckp_fire(kGapPeriod);
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC), "LOSS_OF_SYNC on early gap");
}

void test_ckp_skip_after_silence(void) {
    section("ckp: skip de dentes pós-silêncio (ckp_skip_pulses_after_gap)");
    // Desligado (default 0): sync normal, nada descartado.
    ckp_set_decoder_config(0u, 0u, 0u);
    const uint32_t base0 = g_dbg_skip_after_silence;
    ckp_reach_full_sync();
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC), "skip=0: FULL_SYNC");
    CHECK_EQ(g_dbg_skip_after_silence, base0, "skip=0: nenhum dente descartado");

    // Silêncio ≥ timeout de stall com FULL_SYNC ainda de pé (race com o
    // stall poll do main loop): a própria borda derruba o sync e é descartada,
    // tal como as N-1 seguintes.
    ckp_set_decoder_config(3u, 0u, 0u);
    const uint32_t base1 = g_dbg_skip_after_silence;
    ckp_fire(13000000u);  // > 12.5M ticks (200 ms) → silêncio
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC),
             "silêncio em FULL_SYNC → drop imediato");
    ckp_fire(kNormalPeriod);
    ckp_fire(kNormalPeriod);
    CHECK_EQ(g_dbg_skip_after_silence - base1, 3u, "3 dentes descartados");

    // Depois do skip o bootstrap recomeça limpo e o sync recupera normalmente.
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC), "re-sync após skip");
    CHECK_EQ(g_dbg_skip_after_silence - base1, 3u,
             "dentes normais não são descartados");

    // Caminho normal: o stall poll do main loop derruba o sync ANTES da 1ª borda da nova
    // partida. As N primeiras bordas também têm de ser descartadas.
    ckp_set_decoder_config(0u, 0u, 0u);
    ckp_reach_full_sync();
    ckp_set_decoder_config(3u, 0u, 0u);
    CHECK_TRUE(ckp_stall_poll(ckp_snapshot().last_tim5_capture + 13000000u), "stall detectado pelo poll");
    const uint32_t base2 = g_dbg_skip_after_silence;
    g_ckp_cap += 60000000u;          // ~1 s parado
    ckp_fire(kNormalPeriod);
    ckp_fire(kNormalPeriod);
    ckp_fire(kNormalPeriod);
    CHECK_EQ(g_dbg_skip_after_silence - base2, 3u, "após stall: 3 bordas descartadas");
    ckp_fire(kNormalPeriod);
    CHECK_EQ(g_dbg_skip_after_silence - base2, 3u, "após stall: a 4ª borda já conta");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC), "re-sync após stall + skip");

    ckp_set_decoder_config(0u, 0u, 0u);  // isolamento entre testes
}

void test_ckp_noise_rejection(void) {
    section("ckp: glitch < kMinToothTicks rejected");
    ckp_reach_full_sync();
    const CkpSnapshot before = ckp_snapshot();
    ckp_fire(10u);  // < 50 ticks
    const CkpSnapshot after = ckp_snapshot();
    CHECK_EQ(static_cast<uint8_t>(after.state), static_cast<uint8_t>(SyncState::FULL_SYNC),
             "FULL_SYNC maintained after glitch");
    CHECK_EQ(after.rpm_x10, before.rpm_x10, "rpm unchanged after glitch");
}

void test_ckp_stall_poll(void) {
    section("ckp: stall_poll detects stopped engine");
    ckp_reach_full_sync();
    // Produção: kMinStallTimeoutTicks = 12_500_000 (200 ms @ 62.5 MHz).
    const uint32_t stale = ckp_snapshot().last_tim5_capture + 13000000u;
    CHECK_TRUE(ckp_stall_poll(stale), "stall_poll=true after 208ms (kMinStallTimeoutTicks)");
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC), "LOSS_OF_SYNC after stall");

    // Bench-mode relaxa o timeout para 2 s (gaps de RMT restart do estimulador).
    section("ckp: stall_poll bench-mode usa timeout relaxado (2s)");
    ems::drv::sensors_set_bench_clt_iat(true, 900, 400);
    ckp_reach_full_sync();
    const uint32_t base = ckp_snapshot().last_tim5_capture;
    CHECK_FALSE(ckp_stall_poll(base + 13000000u), "bench: sem stall a 208ms");
    CHECK_TRUE(ckp_stall_poll(base + 130000000u), "bench: stall a 2.08s");
    ems::drv::sensors_set_bench_clt_iat(false, 0, 0);
}

void test_ckp_phantom_rpm_unsync(void) {
    section("ckp: RPM só reportado com sync (ruído em CKP desligado = 0 RPM)");
    ckp_test_reset(); g_ckp_cap = 0u;
    // Bordas periódicas de ruído (ex.: 60 Hz de rede) sem gap → sem sync.
    // RPM reportado deve ficar em 0 mesmo com capturas contínuas.
    for (uint32_t i = 0; i < 6u; ++i) { ckp_fire(kNormalPeriod); }
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::WAIT_GAP), "sem sync (WAIT_GAP)");
    CHECK_EQ(ckp_snapshot().rpm_x10, 0u, "ruído sem sync → RPM 0");
    // Ruído prolongado (simula 60 Hz contínuo por >58 dentes, sem gap)
    for (uint32_t i = 0; i < 200u; ++i) { ckp_fire(kNormalPeriod); }
    CHECK_EQ(ckp_snapshot().rpm_x10, 0u, "RPM continua 0 com ruído contínuo");
    // Com sync real (gap presente) o RPM aparece normalmente.
    ckp_reach_full_sync();
    for (uint32_t i = 0; i < 3u; ++i) { ckp_fire(kNormalPeriod); }
    CHECK_TRUE(ckp_snapshot().rpm_x10 != 0u, "com sync, RPM reportado");
    // E o stall_poll decai o RPM residual após perda de captura sem sync
    // (caso: sync perdido com rpm_x10 ainda populado).
    const uint32_t base = g_ckp_cap;
    ckp_stall_poll(base + 13000000u);  // stall → LOSS_OF_SYNC + rpm=0
    CHECK_EQ(ckp_snapshot().rpm_x10, 0u, "stall zera RPM");
}

void test_ckp_rpm_jump_recovery(void) {
    section("ckp: salto de RPM 3.75x recupera (deadlock do gap-como-normal)");
    // Reproduz a bancada: sync a "800 RPM" e salto p/ "3000" (periodo /3.75).
    // Com a media defasada, dente novo=SPIKE e gap novo cai na banda normal
    // (0.8x media) zerando o contador — sem o decaimento, re-bootstrap nunca
    // dispara e o CKP perfeito fica rejeitado para sempre.
    ckp_reach_full_sync(kNormalPeriod);               // "800 RPM"
    const uint32_t fast = kNormalPeriod * 100u / 375u; // periodo /3.75
    // 10 revolucoes no RPM novo: 57 dentes + gap 3x
    for (uint32_t rev = 0; rev < 10u; ++rev) {
        for (uint32_t i = 0; i < 57u; ++i) { ckp_fire(fast); }
        ckp_fire(fast * 3u);
    }
    const CkpSnapshot s = ckp_snapshot();
    CHECK_TRUE(s.state == SyncState::HALF_SYNC || s.state == SyncState::FULL_SYNC,
               "re-sincronizado apos salto 3.75x");
    CHECK_TRUE(s.rpm_x10 > 0u, "RPM reportado no novo regime");
}

void test_ckp_stall_poll_no_false_positive(void) {
    section("ckp: stall_poll false when teeth are recent");
    ckp_reach_full_sync();
    CHECK_FALSE(ckp_stall_poll(ckp_snapshot().last_tim5_capture + 1000u), "no stall");
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC), "FULL_SYNC maintained");

    // Corrida real de bancada (7 falsos stalls/180s a 700 RPM): a ISR captura
    // um dente ENTRE a leitura de TIM5_CNT no main loop e a comparação —
    // prev_capture fica à frente de tim5_cnt_now e a subtração unsigned dava
    // ~2^32 → falso stall. Elapsed negativo tem de ser tratado como "recente".
    section("ckp: stall_poll imune a captura à frente do CNT lido (corrida ISR)");
    ckp_reach_full_sync();
    const uint32_t cap = ckp_snapshot().last_tim5_capture;
    CHECK_FALSE(ckp_stall_poll(cap - 5000u), "captura 5000 ticks à frente → sem stall");
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC),
             "FULL_SYNC preservado na corrida");
    CHECK_TRUE(ckp_snapshot().rpm_x10 != 0u, "RPM preservado na corrida");
}


void test_ckp_cmp_glitch_count(void) {
    section("ckp: ckp_get_cmp_glitch_count on invalid cam timing");

    ckp_reach_full_sync();
    // ckp_test_reset() inside ckp_reach_full_sync() now also resets s_prev_cmp_capture.

    // First cam edge: s_prev_cmp_capture=0 → skip validation → always accepted.
    const uint32_t cap1 = g_ckp_cap;
    cam_fire(cap1);
    CHECK_EQ(ckp_get_cmp_glitch_count(), 0u, "first cam edge always accepted");

    // Second cam edge too soon (delta=100, expected=58×10000=580000) → glitch
    cam_fire(cap1 + 100u);
    CHECK_EQ(ckp_get_cmp_glitch_count(), 1u, "cam edge too soon → glitch counted");
}

// ═══════════════════════════════════════════════════════════════════════════
// SENSORS — SEGUNDA FASE
// ═══════════════════════════════════════════════════════════════════════════

void test_ckp_prime_on_tooth(void) {
    section("ckp: prime_on_tooth generates prime pulse after bootstrap + target teeth");

    // crank_prime_tooth = 3. Bootstrap = first 3 teeth (prime not called).
    // Teeth 4, 5, 6 call prime_on_tooth with count=1,2,3. At count=3: fires.
    quick_crank_reset();
    ckp_test_reset(); g_ckp_cap = 0u;
    quick_crank_set_prime_context(-400, 500);  // CLT=-40°C, cold engine

    // rpm_x10 = 625000000 / 100000 = 6250 < crank_exit=7000 → cranking mode
    for (uint32_t i = 0u; i < 7u; ++i) { ckp_fire(kCrankPeriod); }

    const uint32_t prime_pw = quick_crank_consume_prime();
    CHECK_TRUE(prime_pw > 0u, "prime pulse generated at 7th cranking tooth (4 post-bootstrap)");
    CHECK_TRUE(prime_pw <= 30000u, "prime_pw ≤ max clamp (30 ms)");

    // One-shot: second consume returns 0
    CHECK_EQ(quick_crank_consume_prime(), 0u, "prime is one-shot");

    // After reset: no prime pending
    quick_crank_reset();
    CHECK_EQ(quick_crank_consume_prime(), 0u, "no prime after quick_crank_reset");

    // Antes do 1º gap o snapshot tem rpm_x10 = 0: o tick de 2 ms do quick_crank_update não
    // pode zerar a contagem do prime enquanto os dentes estão chegando.
    quick_crank_reset();
    ckp_test_reset(); g_ckp_cap = 0u;
    quick_crank_set_prime_context(-400, 500);
    uint32_t t_ms = 1000u;
    for (uint32_t i = 0u; i < 7u; ++i) {
        ckp_fire(kCrankPeriod);
        for (int k = 0; k < 3; ++k) { quick_crank_update(t_ms += 2u, 0u, false, -400, 0); }
    }
    CHECK_TRUE(quick_crank_consume_prime() > 0u,
               "prime dispara mesmo com rpm_x10=0 e ticks de 2 ms entre os dentes");
}

void test_ckp_prime_no_rearm_on_cranking_edge(void) {
    section("ckp: prime nao rearma na borda de cranking (flap de sync / pos-partida)");
    const auto crank_with_prime = [](uint32_t& t_ms, uint32_t rpm_x10, bool sync) {
        for (uint32_t i = 0u; i < 7u; ++i) {
            ckp_fire(kCrankPeriod);
            for (int k = 0; k < 2; ++k) { quick_crank_update(t_ms += 2u, rpm_x10, sync, -400, 0); }
        }
    };

    // (a) flap de sync a meio da partida, dentes continuam a chegar: 1 prime so.
    quick_crank_reset();
    ckp_test_reset(); g_ckp_cap = 0u;
    quick_crank_set_prime_context(-400, 500);
    uint32_t t_ms = 1000u;
    crank_with_prime(t_ms, 3000u, true);
    CHECK_TRUE(quick_crank_consume_prime() > 0u, "1o prime dispara");
    crank_with_prime(t_ms, 0u, false);   // sync perdido: rpm_x10=0, cranking cai
    crank_with_prime(t_ms, 3000u, true); // sync volta
    CHECK_EQ(quick_crank_consume_prime(), 0u, "flap de sync mid-crank: sem 2o prime");

    // (b) motor pegou (rpm >= exit); dip de rpm cru abaixo de exit nao gera prime.
    quick_crank_reset();
    ckp_test_reset(); g_ckp_cap = 0u;
    quick_crank_set_prime_context(-400, 500);
    t_ms = 5000u;
    crank_with_prime(t_ms, 3000u, true);
    CHECK_TRUE(quick_crank_consume_prime() > 0u, "prime antes de pegar");
    crank_with_prime(t_ms, 8000u, true); // pegou; dentes crus ainda < exit
    CHECK_EQ(quick_crank_consume_prime(), 0u, "pos-partida: dip de rpm sem prime");
}

void test_ckp_snap_fields(void) {
    section("ckp: snap fields accurate in FULL_SYNC");

    g_ckp_cap = 0u;
    ckp_reach_full_sync();
    const auto snap = ckp_snapshot();

    // tooth_period_ns = kNormalPeriod ticks * 16 ns/tick
    CHECK_EQ(snap.tooth_period_ns, kNormalPeriod * 16u,
             "tooth_period_ns = ticks × 16");

    // predicted period > 0 (set by predict_next_period_ticks on last normal tooth)
    CHECK_TRUE(snap.predicted_tooth_period_ns > 0u,
               "predicted_tooth_period_ns > 0");

    // With constant period, predicted ≈ actual (trend=0)
    CHECK_EQ(snap.predicted_tooth_period_ns, kNormalPeriod * 16u,
             "predicted_tooth_period_ns = actual at constant speed");

    // rpm_x10 = 625000000 / kNormalPeriod
    CHECK_EQ(snap.rpm_x10, 625000000u / kNormalPeriod, "rpm_x10 correct");

    // last_tim5_capture is updated with each tooth
    CHECK_TRUE(snap.last_tim5_capture > 0u, "last_tim5_capture > 0 after teeth");
}

void test_ckp_tooth_index_progression(void) {
    section("ckp: tooth_index increments; missing gap at 58 → LOSS (no wrap re-fire)");

    g_ckp_cap = 0u;
    ckp_reach_full_sync();  // tooth_index=0 at FULL_SYNC gap
    const uint16_t idx0 = ckp_snapshot().tooth_index;
    CHECK_EQ(idx0, 0u, "tooth_index=0 immediately after gap");

    ckp_fire(kNormalPeriod);
    CHECK_EQ(ckp_snapshot().tooth_index, 1u, "tooth_index=1 after 1 tooth");

    ckp_fire(kNormalPeriod);
    CHECK_EQ(ckp_snapshot().tooth_index, 2u, "tooth_index=2 after 2 teeth");

    // Advance to tooth 57 (fires 55 more teeth: 2+55=57)
    for (uint32_t i = 0u; i < 55u; ++i) { ckp_fire(kNormalPeriod); }
    CHECK_EQ(ckp_snapshot().tooth_index, 57u, "tooth_index=57 after 57 teeth");
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC), "FULL_SYNC at tooth 57");

    // 58th normal without accepted gap must NOT wrap to 0 (would re-schedule
    // teeth 0..N on a phantom second half-rev). Hardening: LOSS_OF_SYNC.
    ckp_fire(kNormalPeriod);
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC),
             "missing gap at tooth 58 → LOSS_OF_SYNC (no index wrap)");
}

void test_ckp_phase_toggle(void) {
    section("ckp: CMP corrects phase_A to kCmpRefHalf; glitch is ignored");

    // CMP does NOT just toggle — it SETS phase_A to kCmpRefHalf (=0→true) at
    // the NEXT gap via advance_phase_half(). A glitch is rejected; the gap then
    // only performs the normal phase toggle.

    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_reach_full_sync();

    // First cam: arms s_prev only. Second: temporal OK + cmp_phase_pending.
    // Timestamps are absolute TIM5 capture values (not relative to g_ckp_cap alone).
    const uint32_t cam_arm = g_ckp_cap + kNormalPeriod * 58u;
    const uint32_t cam_ok1 = cam_arm + kNormalPeriod * 116u;
    cam_fire(cam_arm);
    cam_fire(cam_ok1);
    CHECK_EQ(ckp_get_cmp_glitch_count(), 0u, "first pair of cam edges not glitches");
    ckp_feed_n_then_gap(kWheelNormalTeeth);  // gap applies pending CMP correction
    CHECK_EQ(ckp_snapshot().phase_A, true, "first CMP corrects phase_A to kCmpRefHalf (true)");

    // Next validated cam: delta = 116× from last accepted (cam_ok1).
    const uint32_t cam_ok2 = cam_ok1 + kNormalPeriod * 116u;
    cam_fire(cam_ok2);
    CHECK_EQ(ckp_get_cmp_glitch_count(), 0u, "follow-up cam edge not a glitch");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(ckp_snapshot().phase_A, true, "second CMP corrects phase_A to kCmpRefHalf (true)");

    // Glitch: delta from prev valid CMP is too small → rejected.
    cam_fire(cam_ok2 + 10u);
    CHECK_EQ(ckp_get_cmp_glitch_count(), 1u, "glitch cam edge counted");
    const bool phase_before = ckp_snapshot().phase_A;  // true
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(ckp_snapshot().phase_A, !phase_before, "after glitch: phase_A toggles normally (no CMP correction)");
}

// (all includes moved to top of file)

// ============================================================================
// TABLE3D
// ============================================================================


// A real tooth edge missed by the sensor must never shift the angle of the
// following teeth: the gap then arrives after 56 teeth → explicit sync loss.
void test_ckp_lost_tooth_loses_sync(void) {
    section("ckp: one lost tooth → LOSS_OF_SYNC at the next gap (no off-by-one angle)");
    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_reach_full_sync();
    for (uint32_t i = 0u; i < 20u; ++i) { ckp_fire(kNormalPeriod); }
    ckp_fire(2u * kNormalPeriod);                 // tooth 21 missing (2 periods)
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC),
             "2-period interval at tooth 20 is a misplaced gap → LOSS_OF_SYNC at once");
    for (uint32_t i = 0u; i < 36u; ++i) { ckp_fire(kNormalPeriod); }
    ckp_fire(kGapPeriod);                         // real gap: 36 teeth since loss
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC), "first gap after loss not trusted");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::HALF_SYNC), "next full revolution → HALF_SYNC");
}

// Noise mid-tooth: before 0.5 period it is ignored; after, it stands in for
// the real edge, and the real edge then replaces it — never an extra tooth.
void test_ckp_noise_never_adds_or_loses_teeth(void) {
    section("ckp: noise pulse at f = 0.2 / 0.6 / 0.8 / 0.9 of a tooth keeps tooth_index exact");
    const uint32_t fr[4] = {2u, 6u, 8u, 9u};
    for (uint32_t k = 0u; k < 4u; ++k) {
        ckp_test_reset(); g_ckp_cap = 0u;
        ckp_reach_full_sync();
        for (uint32_t i = 0u; i < 10u; ++i) { ckp_fire(kNormalPeriod); }
        const uint32_t early = kNormalPeriod * fr[k] / 10u;
        ckp_fire(early);                          // noise
        ckp_fire(kNormalPeriod - early);          // real tooth 11
        CHECK_EQ(ckp_snapshot().tooth_index, 11u, "tooth_index exact after noise");
        for (uint32_t i = 0u; i < 46u; ++i) { ckp_fire(kNormalPeriod); }
        ckp_fire(kGapPeriod);
        CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
                 static_cast<uint8_t>(SyncState::FULL_SYNC), "gap still accepted (57 teeth)");
        CHECK_EQ(ckp_snapshot().tooth_index, 0u, "index 0 after gap");
    }
}

// Noise at f >= 0.9 is out of the "substitute" path: it is taken as the tooth itself (early) and
// the real edge that follows is dropped as noise. The index stays exact; the only cost is the
// capture timestamp being early by (1 - f) of a period (<= 0.1 tooth = 0.6 deg of crank).
void test_ckp_noise_above_substitute_threshold(void) {
    section("ckp: noise at f = 0.95 / 0.99 stands in for the tooth, index exact, error <= 0.1 tooth");
    const uint32_t fr[2] = {95u, 99u};
    for (uint32_t k = 0u; k < 2u; ++k) {
        ckp_test_reset(); g_ckp_cap = 0u;
        ckp_reach_full_sync();
        for (uint32_t i = 0u; i < 10u; ++i) { ckp_fire(kNormalPeriod); }
        const uint32_t early = kNormalPeriod * fr[k] / 100u;
        ckp_fire(early);                          // noise taken as tooth 11
        const uint32_t cap_noise = ckp_snapshot().last_tim5_capture;
        ckp_fire(kNormalPeriod - early);          // real tooth 11, dropped as noise
        CHECK_EQ(ckp_snapshot().tooth_index, 11u, "tooth_index exact");
        CHECK_TRUE(ckp_snapshot().last_tim5_capture == cap_noise, "capture stays on the early edge");
        CHECK_TRUE((kNormalPeriod - early) * 10u <= kNormalPeriod, "timestamp error <= 0.1 tooth");
        for (uint32_t i = 0u; i < 46u; ++i) { ckp_fire(kNormalPeriod); }
        ckp_fire(kGapPeriod);
        CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
                 static_cast<uint8_t>(SyncState::FULL_SYNC), "gap still accepted (57 teeth)");
    }
}

// Noise right AFTER a real tooth must not replace that tooth's timestamp.
void test_ckp_noise_after_tooth_keeps_real_edge(void) {
    section("ckp: noise 0.2 period after a real tooth leaves its capture untouched");
    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_reach_full_sync();
    for (uint32_t i = 0u; i < 10u; ++i) { ckp_fire(kNormalPeriod); }
    const uint32_t real_edge = g_ckp_cap;
    ckp_fire(kNormalPeriod / 5u);                 // noise at +0.2
    CHECK_EQ(ckp_snapshot().last_tim5_capture, real_edge, "real tooth capture kept");
    CHECK_EQ(ckp_snapshot().tooth_index, 10u, "index unchanged");
    ckp_fire(kNormalPeriod - kNormalPeriod / 5u); // next real tooth
    CHECK_EQ(ckp_snapshot().tooth_index, 11u, "next tooth counted once");
}

// ── Atividade do virabrequim independente de sync (gate de Flash / teste de saídas) ──
// Alimenta `n` bordas periódicas de período `period` ticks, sem gap, e posiciona
// TIM5_CNT na última captura (leitura "agora" do gate).
static void ckp_feed_periodic(uint32_t n, uint32_t period) {
    for (uint32_t i = 0u; i < n; ++i) { ckp_fire(period); }
    ems_test_tim5_cnt = g_ckp_cap;
}

void test_ckp_crank_activity_gate(void) {
    section("ckp: ckp_engine_still — ruído 60/120 Hz libera, cranking sem sync bloqueia");

    // Sem nenhuma borda: parado.
    ckp_test_reset(); g_ckp_cap = 0u; ems_test_tim5_cnt = 0u;
    CHECK_TRUE(ckp_engine_still(ems_test_tim5_cnt), "sem bordas → parado");
    CHECK_FALSE(ckp_crank_active(ems_test_tim5_cnt), "sem bordas → sem atividade");

    // Ruído de rede 60 Hz (62,5 MHz / 60 = 1 041 667 ticks), sem gap: NÃO é cranking.
    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_feed_periodic(40u, 1041667u);
    CHECK_EQ(ckp_snapshot().rpm_x10, 0u, "60 Hz: rpm gated a 0");
    CHECK_FALSE(ckp_crank_active(ems_test_tim5_cnt), "60 Hz sem gap: não é atividade de motor");
    CHECK_TRUE(ckp_engine_still(ems_test_tim5_cnt), "60 Hz sem gap: gate de burn libera");

    // Ripple de retificador 120 Hz (520 833 ticks): ainda abaixo do piso de cranking.
    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_feed_periodic(40u, 520833u);
    CHECK_EQ(ckp_snapshot().rpm_x10, 0u, "120 Hz: rpm gated a 0");
    CHECK_FALSE(ckp_crank_active(ems_test_tim5_cnt), "120 Hz sem gap: não é atividade de motor");
    CHECK_TRUE(ckp_engine_still(ems_test_tim5_cnt), "120 Hz sem gap: gate de burn libera");

    // Cranking real a 150 RPM (416 667 ticks/dente) ainda sem sync: bloqueia.
    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_feed_periodic(10u, 416667u);
    CHECK_EQ(ckp_snapshot().rpm_x10, 0u, "150 RPM sem sync: rpm_x10 == 0 (o bug do gate antigo)");
    CHECK_TRUE(ckp_crank_active(ems_test_tim5_cnt), "150 RPM sem sync: atividade detectada");
    CHECK_FALSE(ckp_engine_still(ems_test_tim5_cnt), "150 RPM sem sync: burn bloqueado");

    // Passado o timeout de stall sem bordas (200 ms = 12,5 M ticks) volta a ser "parado".
    ems_test_tim5_cnt = g_ckp_cap + 13000000u;
    CHECK_FALSE(ckp_crank_active(ems_test_tim5_cnt), "silêncio > timeout de stall → sem atividade");
    CHECK_TRUE(ckp_engine_still(ems_test_tim5_cnt), "silêncio > timeout de stall → parado");

    // Wrap de 32 bits do TIM5: capturas perto de 0xFFFFFFFF, leitura já após o wrap.
    ckp_test_reset(); g_ckp_cap = 0xFFFFF000u;
    ckp_feed_periodic(10u, 416667u);           // g_ckp_cap dá a volta
    CHECK_TRUE(g_ckp_cap < 0xFFFFF000u, "capturas atravessaram o wrap de 32 bits");
    CHECK_TRUE(ckp_crank_active(ems_test_tim5_cnt), "wrap: atividade detectada");
    ems_test_tim5_cnt = g_ckp_cap + 13000000u;  // também atravessa o wrap
    CHECK_FALSE(ckp_crank_active(ems_test_tim5_cnt), "wrap: silêncio após o wrap → sem atividade");

    // Leitura de TIM5_CNT ANTES da última captura (ISR entrou depois da leitura): conta como recente.
    ckp_test_reset(); g_ckp_cap = 0u;
    ckp_feed_periodic(10u, 416667u);
    ems_test_tim5_cnt = g_ckp_cap - 1000u;
    CHECK_TRUE(ckp_crank_active(ems_test_tim5_cnt), "captura mais nova que a leitura → recente");

    // Motor girando com sync completo: nunca "parado".
    ckp_reach_full_sync();
    ems_test_tim5_cnt = g_ckp_cap;
    CHECK_FALSE(ckp_engine_still(ems_test_tim5_cnt), "FULL_SYNC girando → não parado");

    ckp_test_reset(); g_ckp_cap = 0u; ems_test_tim5_cnt = 0u;  // isolamento entre testes
}
