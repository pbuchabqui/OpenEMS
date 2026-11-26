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
#include "engine/limp_gating.h"
#include "engine/constants.h"
#include "engine/cut_reason.h"
#include "engine/spark_skip.h"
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
extern volatile uint32_t ems_test_cam_gpio_idr;

using namespace ems::drv;
using namespace ems::engine;
using namespace ems::app;
using namespace ems::hal;

void test_ecu_sched_setters(void) {
    section("ecu_sched: reset / setters / getters");
    ecu_sched_test_reset();

    // Defaults after reset: advance=10, dwell=140625, inj_pw=140625, eoi=355
    CHECK_EQ(ecu_sched_test_get_advance_x10(), 100, "default advance=10.0°");
    CHECK_EQ(ecu_sched_test_get_dwell_ticks(), 140625u, "default dwell=140625");
    CHECK_EQ(ecu_sched_test_get_inj_pw_ticks(), 140625u, "default inj_pw=140625");
    CHECK_EQ(ecu_sched_test_get_eoi_lead_deg(), 355u, "default eoi=355° (open-valve)");

    // Individual setters
    ecu_sched_set_advance_x10(-35);
    CHECK_EQ(ecu_sched_test_get_advance_x10(), -35, "set_advance_x10(-3.5°) keeps sign and tenth");

    ecu_sched_set_dwell_ticks(30000u);
    CHECK_EQ(ecu_sched_test_get_dwell_ticks(), 30000u, "set_dwell_ticks(187500)");

    ecu_sched_set_inj_pw_ticks(15000u);
    CHECK_EQ(ecu_sched_test_get_inj_pw_ticks(), 15000u, "set_inj_pw_ticks(15000)");

    ecu_sched_set_eoi_lead_deg(50u);
    CHECK_EQ(ecu_sched_test_get_eoi_lead_deg(), 50u, "set_eoi_lead_deg(50)");

    // commit_calibration sets all four atomically
    ecu_sched_commit_calibration_x10(253, 25000u, 18000u, 55u);
    CHECK_EQ(ecu_sched_test_get_advance_x10(), 253, "commit: advance=25.3°");
    CHECK_EQ(ecu_sched_test_get_dwell_ticks(),  25000u, "commit: dwell=25000");
    CHECK_EQ(ecu_sched_test_get_inj_pw_ticks(), 18000u, "commit: inj_pw=18000");
    CHECK_EQ(ecu_sched_test_get_eoi_lead_deg(),  55u, "commit: eoi=55");

    // Calibration clamp: advance > 719 → clamped
    ecu_sched_set_advance_x10(800);
    CHECK_EQ(ecu_sched_test_get_advance_x10(), 600, "advance > 60° → clamped to 60°");
    CHECK_EQ(ecu_sched_test_get_calibration_clamp_count(), 1u, "clamp count=1");

    // reset_diagnostic_counters
    ecu_sched_reset_diagnostic_counters();
    CHECK_EQ(ecu_sched_test_get_calibration_clamp_count(), 0u, "clamp_count=0 after reset");
    CHECK_EQ(ecu_sched_test_get_late_event_count(), 0u, "late_count=0 after reset");
}

void test_ecu_sched_angle_table(void) {
    section("ecu_sched: schedule_on_tooth populates angle table in FULL_SYNC");
    ecu_sched_test_reset();
    ecu_sched_set_advance_x10(150);
    ecu_sched_set_dwell_ticks(140625u);
    ecu_sched_set_inj_pw_ticks(125000u);
    ecu_sched_set_eoi_lead_deg(60u);

    // Reach full sync — schedule_on_tooth fires each CKP tooth hook
    g_ckp_cap = 0u;
    ckp_reach_full_sync();
    // After gap tooth, scheduler should have emitted events for 4 cylinders
    const uint8_t tbl_sz = ecu_sched_test_angle_table_size();
    CHECK_TRUE(tbl_sz > 0u, "angle table has events after FULL_SYNC");
    // Presync: per cylinder DWELL + SPARK + INJ_ON (INJ_OFF is timed) = 12,
    // plus a duplicate DWELL entry when its window spans tooth 0.
    CHECK_TRUE(tbl_sz >= 12u, "angle table has ≥12 events (4 × DWELL/SPARK/INJ_ON)");

    // Inspect first valid event: should be one of ECU_ACT_*
    uint8_t tooth, ch, action, phase;
    uint16_t frac;
    const uint8_t ok = ecu_sched_test_get_angle_event(0u, &tooth, &frac, &ch, &action, &phase);
    CHECK_EQ(ok, 1u, "event[0] is valid");
    CHECK_TRUE(action <= ECU_ACT_SPARK, "action in [0,3] (DWELL/SPARK/INJ)");
    CHECK_TRUE(tooth < 58u, "tooth_index < kRealTeeth60_2");
}

// ── Transição wasted-spark ↔ sequencial via bordas CMP reais ────────────────
// Ao contrário dos outros testes sequenciais (que dão bypass ao gate com
// ckp_test_set_cmp_confirms(2u)), este conduz o caminho NUNCA testado: a
// validação temporal em ckp_tim5_ch2_isr via cam_fire(). Reproduz o sintoma
// de bancada ("ao ligar o CMP nada muda") com entradas ideais.
//
// Mecânica do timing: cada ckp_feed_n_then_gap(55) avança g_ckp_cap por
// 58×período (55 normais + gap 3×período). CMP dispara 1×/720° = 2 revs =
// 116×período, que é exactamente expected = 2×kRealTeethPerRev(58)×período em
// ckp_tim5_ch2_isr → a 2ª borda cai no centro da janela ±25%.
void test_ecu_sched_wasted_to_sequential(void) {
    section("ecu_sched: transição wasted→sequencial via CMP real (cam_fire)");
    ecu_sched_test_reset();
    // Janela de dente CMP desabilitada (default), defensivo contra herança de
    // estado de testes anteriores no mesmo processo.
    ems::engine::cmp_window_open_tooth  = 0u;
    ems::engine::cmp_window_close_tooth = 0u;

    // 1) FULL_SYNC sem CMP → wasted-spark (presync).
    ckp_reach_full_sync();                       // reseta g_ckp_cap=0, dirige o hook
    ckp_feed_n_then_gap(kWheelNormalTeeth);                     // 1 rev extra em wasted
    CHECK_EQ(ckp_snapshot().cmp_confirms, 0u, "cmp_confirms=0 sem CMP");
    CHECK_TRUE(ecu_sched_test_get_presync_revs() > 0u, "presync_revs>0 (wasted a correr)");
    CHECK_EQ(ecu_sched_test_get_seq_revs(), 0u, "seq_revs=0 (ainda não sequencial)");
    CHECK_EQ(ecu_sched_is_sequential(), 0u, "is_sequential=0 sem CMP");

    // 2) 1ª borda CMP: só arma s_prev (confirms=0). 2ª: 1.º confirm (ainda <2).
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 0u, "1ª borda CMP só arma timestamp");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);                     // +2 revs → g_ckp_cap += 116×período
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 1u, "2ª borda → cmp_confirms=1");
    CHECK_EQ(ecu_sched_is_sequential(), 0u, "1 confirm insuficiente: continua wasted");

    // 3) 3ª borda CMP: delta = 116×período → cmp_confirms=2.
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 2u, "3ª borda coerente → cmp_confirms=2");
    CHECK_EQ(ckp_get_cmp_glitch_count(), 0u, "nenhuma borda CMP rejeitada");

    // 4) Próximas fronteiras de revolução → gate abre → Calculate_Sequential_Cycle.
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_TRUE(ecu_sched_test_get_seq_revs() > 0u, "seq_revs>0 após CMP confirmado");
    CHECK_EQ(ecu_sched_is_sequential(), 1u, "is_sequential=1: entrou em sequencial");

    // 5) Fallback CMP-ausente (Parte C-#2): mantendo o sincronismo mas SEM novas
    //    bordas de came, o contador de revoluções desde a última borda ultrapassa
    //    kMaxRevsWithoutCmp (6 em produção; 60 só em bench-mode para tolerar
    //    gaps do estimulador RMT) → cmp_confirms zera → o agendador reverte a wasted.
    for (uint32_t i = 0; i < 7u; ++i) { ckp_feed_n_then_gap(kWheelNormalTeeth); }
    CHECK_EQ(ckp_snapshot().cmp_confirms, 0u, "sem came >6 revs → cmp_confirms zerado");
    CHECK_EQ(ecu_sched_is_sequential(), 0u, "fallback: reverteu a wasted-spark");
}

// ── Revalidação CMP após perda de sync do CKP ───────────────────────────────
// Perda de sync zera cmp_confirms (interno + export): exige 2 bordas CMP
// frescas antes de reabrir sequencial (evita 1 borda reabrir com fase velha).
void test_ecu_sched_cmp_revalidation_after_sync_loss(void) {
    section("ecu_sched: perda de sync fecha gate sequencial até 2 bordas CMP frescas");
    ecu_sched_test_reset();
    ems::engine::cmp_window_open_tooth  = 0u;
    ems::engine::cmp_window_close_tooth = 0u;

    // 1) FULL_SYNC + arm + 2 confirms → sequencial.
    ckp_reach_full_sync();
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);                          // arma s_prev
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);                          // confirms=1
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);                          // confirms=2
    CHECK_EQ(ckp_snapshot().cmp_confirms, 2u, "3 bordas (arm+2) → cmp_confirms=2");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(ecu_sched_is_sequential(), 1u, "sequencial activo antes da perda");

    // 2) Gap prematuro → LOSS; confirms zerados (ambos os contadores).
    ckp_feed_n_then_gap(25u);
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::LOSS_OF_SYNC), "gap prematuro → LOSS_OF_SYNC");
    CHECK_EQ(ckp_snapshot().cmp_confirms, 0u, "perda de sync: cmp_confirms=0");

    // 3) Resync SEM came fresco → wasted.
    ckp_feed_n_then_gap(kWheelNormalTeeth);                     // LOSS → HALF_SYNC
    ckp_feed_n_then_gap(kWheelNormalTeeth);                     // HALF → FULL_SYNC
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC), "resync completo");
    CHECK_EQ(ecu_sched_is_sequential(), 0u, "pós-resync sem came fresco: fica em wasted");

    // 4) LOSS limpou s_prev → 1ª borda arma, 2ª/3ª confirmam.
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 0u, "1ª borda pós-LOSS só arma");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 1u, "2ª borda fresca → confirms=1");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 2u, "3ª borda fresca → confirms=2");
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(ecu_sched_is_sequential(), 1u, "sequencial retomado após revalidação");
}

// Ruído no pino CMP (came desligado, PA1 a flutuar) gera bordas fantasma em
// posições de virabrequim ALEATÓRIAS. O gate de consistência de posição
// (ckp_tim5_ch2_isr) exige que bordas consecutivas ocorram no mesmo tooth_index:
// ruído nunca junta 2 coerentes → cmp_confirms não chega a 2 → fica em wasted.
void test_ecu_sched_noise_rejects_sequential(void) {
    section("ecu_sched: ruído CMP (posição inconsistente) NÃO entra em sequencial");
    ecu_sched_test_reset();
    ems::engine::cmp_window_open_tooth  = 0u;
    ems::engine::cmp_window_close_tooth = 0u;
    ckp_reach_full_sync();                                   // FULL_SYNC, tooth 0

    // Borda 1 no dente 5 → só arma s_prev (confirms=0).
    for (uint32_t i = 0; i < 5u; ++i) { ckp_fire(kNormalPeriod); }
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 0u, "1ª borda só arma timestamp");

    // Borda 2 ~2 revs no mesmo dente 5 → 1.º confirm (ancora posição).
    for (uint32_t i = 0; i < 52u; ++i) { ckp_fire(kNormalPeriod); } ckp_fire(kNormalPeriod * 3u);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    for (uint32_t i = 0; i < 5u; ++i) { ckp_fire(kNormalPeriod); }
    cam_fire(g_ckp_cap);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 1u, "2ª borda coerente → confirms=1");

    // Borda 3 noutro dente (25≠5): passa temporal, falha posição → confirms→0.
    for (uint32_t i = 0; i < 52u; ++i) { ckp_fire(kNormalPeriod); } ckp_fire(kNormalPeriod * 3u);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    for (uint32_t i = 0; i < 25u; ++i) { ckp_fire(kNormalPeriod); }   // tooth 25
    cam_fire(g_ckp_cap);
    CHECK_TRUE(ckp_snapshot().cmp_confirms < 2u, "borda em dente inconsistente não confirma");

    // Mais bordas em dentes sempre diferentes → nunca acumula 2 coerentes.
    const uint8_t teeth[3] = {40u, 12u, 33u};
    for (uint8_t k = 0; k < 3u; ++k) {
        for (uint32_t i = 0; i < 30u; ++i) { ckp_fire(kNormalPeriod); } ckp_fire(kNormalPeriod * 3u);
        ckp_feed_n_then_gap(kWheelNormalTeeth);
        for (uint32_t i = 0; i < teeth[k]; ++i) { ckp_fire(kNormalPeriod); }
        cam_fire(g_ckp_cap);
    }
    CHECK_TRUE(ckp_snapshot().cmp_confirms < 2u, "ruído nunca atinge cmp_confirms=2");
    ckp_feed_n_then_gap(kWheelNormalTeeth); ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(ecu_sched_is_sequential(), 0u, "permanece em wasted-spark sob ruído CMP");
}

// Após fallback a wasted (came ausente), o came RECONECTADO tem de recuperar o
// sequencial. Reproduz o deadlock: s_prev_cmp_capture fica obsoleto (borda real de
// há muitas revs) e cada borda reconectada é rejeitada por tempo contra ele. O
// resync por rejeições consecutivas (kCmpRejectResync) larga a referência e recupera.
void test_ecu_sched_recovers_after_fallback(void) {
    section("ecu_sched: recupera sequencial após fallback (came reconectado)");
    ecu_sched_test_reset();
    ems::engine::cmp_window_open_tooth  = 0u;
    ems::engine::cmp_window_close_tooth = 0u;
    ckp_reach_full_sync();

    // Entra em sequencial: arm + 2 confirms no tooth 0.
    cam_fire(g_ckp_cap);                                      // arm
    ckp_feed_n_then_gap(kWheelNormalTeeth); ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);                                      // confirms=1
    ckp_feed_n_then_gap(kWheelNormalTeeth); ckp_feed_n_then_gap(kWheelNormalTeeth);
    cam_fire(g_ckp_cap);                                      // confirms=2
    ckp_feed_n_then_gap(kWheelNormalTeeth); ckp_feed_n_then_gap(kWheelNormalTeeth);
    CHECK_EQ(ckp_snapshot().cmp_confirms, 2u, "pré: sequencial (cmp_confirms=2)");
    CHECK_EQ(ecu_sched_is_sequential(), 1u, "pré: is_sequential=1");

    // "Desconecta": >60 revs sem came (kMaxRevsWithoutCmp) → #2 fallback → wasted.
    // s_prev fica obsoleto.
    for (uint32_t i = 0; i < 61u; ++i) { ckp_feed_n_then_gap(kWheelNormalTeeth); }
    CHECK_EQ(ckp_snapshot().cmp_confirms, 0u, "fallback: cmp_confirms=0");
    CHECK_EQ(ecu_sched_is_sequential(), 0u, "fallback: wasted");

    // "Reconecta": bordas coerentes no tooth 0. Sem o resync, todas seriam rejeitadas
    // por tempo contra o s_prev obsoleto (deadlock). Com o resync, recupera.
    for (uint8_t e = 0; e < 6u; ++e) {
        cam_fire(g_ckp_cap);
        ckp_feed_n_then_gap(kWheelNormalTeeth); ckp_feed_n_then_gap(kWheelNormalTeeth);
    }
    CHECK_EQ(ckp_snapshot().cmp_confirms, 2u, "recuperou: cmp_confirms=2 após reconexão");
    CHECK_EQ(ecu_sched_is_sequential(), 1u, "recuperou: voltou a sequencial");
}

void test_ecu_sched_inhibit_midcharge(void) {
    section("ecu_sched: inibir uma bobina já carregando deixa o dwell terminar (sem faísca antecipada)");
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(1000000u);
    ecu_sched_test_pulse_ign(0u, 3000u);     // bobina 0 vai a HIGH agora; SPARK em +3 ms
    CHECK_EQ(ecu_sched_test_get_evt_count(), 1u, "SPARK agendado");

    auto lows = [] {
        uint32_t v[24] = {};
        ecu_sched_get_pin_counts_u32x24(v);
        uint32_t n = 0u;
        for (uint8_t i = 0u; i < 8u; ++i) { n += v[i * 3u + 1u]; }
        return n;
    };
    const uint32_t lows_before = lows();
    ecu_sched_set_ign_inhibit_mask(0x01u);   // inibe a bobina que está carregando
    CHECK_EQ(lows(), lows_before, "pino NÃO foi forçado a LOW (sem faísca fora de hora)");
    CHECK_EQ(ecu_sched_test_get_evt_count(), 1u, "SPARK pendente preservado");

    ecu_sched_test_set_tim5_cnt(1000000u + 200000u);   // além de +3 ms (187500 ticks)
    ecu_sched_evt_dispatch();
    CHECK_EQ(lows(), lows_before + 1u, "dwell termina no SPARK programado (LOW 1x)");
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "fila vazia depois do SPARK");

    // Caso comum: o SPARK só é armado ~1 dente antes de disparar, então durante quase todo o
    // dwell ele AINDA NÃO está na fila. A bobina carregando também não pode ser forçada a LOW.
    ecu_sched_set_ign_inhibit_mask(0u);
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(2000000u);
    ecu_sched_test_pulse_ign(1u, 3000u);
    uint32_t ts = 0u;
    uint8_t ch = 0xFFu;
    uint8_t high = 1u;
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, &ch, &high), 1u, "pré: SPARK está na fila");
    CHECK_EQ(high, 0u, "pré: o evento é a borda de faísca");
    ecu_sched_test_drop_queued_events();
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, &ch, &high), 0u, "SPARK saiu da fila");
    CHECK_EQ(ecu_sched_test_ign_pin_level(1u), 1u, "bobina 1 continua HIGH");
    ecu_sched_set_ign_inhibit_mask(0x02u);
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "sem SPARK na fila: inibir não cria evento");
    CHECK_EQ(ecu_sched_test_ign_pin_level(1u), 1u, "sem SPARK na fila: bobina carregando continua HIGH");

    // Bobina em LOW com DWELL pendente: o evento é descartado e o pino fica LOW.
    ecu_sched_set_ign_inhibit_mask(0u);
    ecu_sched_test_reset();
    ecu_sched_test_all_outputs_safe();
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 0u, "pré: bobina 0 em LOW");
    CHECK_TRUE(ecu_sched_test_queue_dwell(0u, 4000u), "DWELL futuro enfileirado");
    high = 0u;
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, &ch, &high), 1u, "fila tem o DWELL");
    CHECK_EQ(high, 1u, "evento pendente é a subida do dwell");
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 0u, "enfileirar não tira a bobina de LOW");
    ecu_sched_set_ign_inhibit_mask(0x01u);
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "bobina em LOW: DWELL pendente é descartado");
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, &ch, &high), 0u, "fila vazia, não só a contagem");
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 0u, "bobina continua em LOW");
    ecu_sched_set_ign_inhibit_mask(0u);
}

void test_ecu_sched_on_stall(void) {
    section("ecu_sched: stall esvazia a fila e não agenda o fim no tempo");
    ecu_sched_test_reset();
    ecu_sched_test_all_outputs_safe();
    ecu_sched_test_set_tim5_cnt(1000000u);
    ecu_sched_test_pulse_ign(0u, 3000u);
    CHECK_EQ(ecu_sched_test_get_evt_count(), 1u, "evento armado antes do stall");
    EcuSchedDiagSnapshot before{};
    ecu_sched_get_diag_snapshot(&before);
    ecu_sched_on_stall();
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "stall esvazia a fila");
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 0u, "stall põe a bobina em safe");
    EcuSchedDiagSnapshot after{};
    ecu_sched_get_diag_snapshot(&after);
    CHECK_EQ(after.clear_all_count, before.clear_all_count + 1u, "contador de clear sobe");
    CHECK_EQ(after.evt_inserted, before.evt_inserted, "stall com SPARK na fila não enfileira outro");

    // Bobina HIGH e SPARK fora da fila: end_active_outputs_on_time() armaria um SPARK.
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(2000000u);
    ecu_sched_test_pulse_ign(0u, 3000u);
    ecu_sched_test_drop_queued_events();
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "SPARK removido, dwell ainda armado");
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 1u, "bobina continua HIGH");
    ecu_sched_get_diag_snapshot(&before);
    ecu_sched_on_stall();
    ecu_sched_get_diag_snapshot(&after);
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "fila continua vazia");
    CHECK_EQ(after.evt_inserted, before.evt_inserted,
             "stall não chama end_active_outputs_on_time");
    CHECK_EQ(after.clear_all_count, before.clear_all_count + 1u, "clear também sem SPARK na fila");
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 0u, "saída forçada a safe");
}

void test_limp_gating_cut_families(void) {
    section("limp_gating: uma família de corte por vez, máscara incluída");
    using namespace ems::engine;
    const uint16_t prev_boost = boost_cut_map_bar_x100;
    const uint16_t prev_lam_to = lambda_protect_timeout_ms;
    lambda_protect_timeout_ms = 2000u;
    boost_cut_map_bar_x100 = 0u;

    auto healthy = []() {
        LimpGatingInputs in{};
        in.rpm_x10 = 8000u;
        in.map_bar_x100 = 40u;
        in.clt_degc_x10 = 900;
        in.oil_press_bar_x1000 = 4000u;
        in.lambda_x1000 = 1000u;
        in.lambda_valid = true;
        in.lambda_target_x1000 = 1000u;
        in.tps_pct_x10 = 100u;
        in.full_sync = true;
        in.now_ms = 5000u;
        in.inj_duty_pct = 10u;
        return in;
    };
    auto begin = []() {
        limp_gating_test_reset();
        spark_skip_reset();
        ecu_sched_test_reset();
    };

    begin();
    {
        const auto r = limp_gating_update(healthy());
        CHECK_EQ(r.inj_inhibit_mask, 0u, "base: injeção livre");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "base: ignição livre");
        CHECK_EQ(g_fuel_cut_reasons, 0u, "base: sem razão de corte");
    }

    begin();
    {
        auto in = healthy();
        in.rpm_x10 = rev_limit_rpm_x10;
        const auto r = limp_gating_update(in);
        CHECK_TRUE(r.rev_limit_active, "rev limit arma no hard");
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "rev limit corta os injetores");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "rev limit de produção não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutRevLimit) != 0u, "razão rev limit");
        CHECK_TRUE(r.allow_ignition, "faísca continua no rev limit");
    }

    begin();
    {
        // Falha fatal (SYSCLK fora do PLL): corta os dois, e o PROTECT inteiro não desliga.
        auto in = healthy();
        in.fatal_cut = true;
        limp_gating_set_protect_disable(kProtectDisWritable);
        const auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "fatal corta injeção mesmo com PROTECT todo desligado");
        CHECK_EQ(r.ign_inhibit_mask, 0x0Fu, "fatal corta faísca mesmo com PROTECT todo desligado");
        CHECK_TRUE(r.fuel_protect_cut, "fatal conta como fuel_protect (bloqueia o prime)");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutDiagCrit) != 0u, "razão publicada (combustível)");
        CHECK_TRUE((g_spark_cut_reasons & kSparkCutDiagCrit) != 0u, "razão publicada (faísca)");
        limp_gating_set_protect_disable(0u);
    }

    begin();
    {
        auto in = healthy();
        in.flood_clear = true;
        const auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "flood corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "flood não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutFlood) != 0u, "razão flood");
    }

    begin();
    {
        auto in = healthy();
        in.oil_fault = true;
        const auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "óleo em falha corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0x0Fu, "óleo em falha corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutOilPress) != 0u, "razão óleo");
        CHECK_TRUE((g_spark_cut_reasons & kSparkCutOilPress) != 0u, "faísca pelo óleo");
    }

    begin();
    {
        auto in = healthy();
        in.fuel_press_fault = true;
        const auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "rail corta injeção acima de 500 rpm");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "rail não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutFuelRail) != 0u, "razão rail");
    }

    begin();
    {
        auto in = healthy();
        in.rpm_x10 = 25000u;
        in.map_bar_x100 = 80u;
        in.lambda_x1000 = 1300u;
        in.now_ms = 10000u;
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0u, "lambda: o primeiro tick só arma o timer");
        in.now_ms = 12000u;
        r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "lambda lean no tempo corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "lambda não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutLambda) != 0u, "razão lambda");
        CHECK_TRUE(r.allow_ignition, "faísca continua no corte de lambda");
    }

    // SEG-10: WBO2 que CAI dentro da banda arma o corte (antes falhava-aberto: o timer
    // nunca expirava sem lambda_valid). Restaura ao sair da banda mesmo sem O2.
    begin();
    {
        auto in = healthy();
        in.rpm_x10 = 25000u;
        in.map_bar_x100 = 80u;
        in.tps_pct_x10 = 800u;        // WOT: fora da condição de "lift" do restore
        in.lambda_valid = true;       // WBO2 presente e são
        in.now_ms = 9000u;
        (void)limp_gating_update(in); // leitura válida establishes ever_valid
        in.lambda_valid = false;      // CAN drop em plena carga
        in.now_ms = 10000u;
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0u, "lambda cego: primeiro tick após drop ainda não corta");
        in.now_ms = 12000u;
        r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "lambda cego no tempo corta (não falha-aberto)");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutLambda) != 0u, "razão lambda (cego)");
        in.now_ms = 12500u;
        r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "lambda cego: corte segura enquanto na banda");
        in.map_bar_x100 = 30u;        // sai da banda de carga (lift)
        in.now_ms = 13000u;
        r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0u, "lambda cego: sair da banda restaura sem O2");
    }

    // SEG-10: motor SEM WBO2 instalado (nunca houve leitura válida) não corta por cego
    // — open-loop é legítimo; o corte por cego só vale quando o sensor caiu.
    begin();
    {
        auto in = healthy();
        in.rpm_x10 = 25000u;
        in.map_bar_x100 = 80u;
        in.tps_pct_x10 = 800u;
        in.lambda_valid = false;
        in.now_ms = 10000u;
        (void)limp_gating_update(in);
        in.now_ms = 15000u;           // 5 s > timeout, mas nunca houve WBO2
        const auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0u, "sem WBO2 instalado: não corta por cego (open-loop)");
    }

    begin();
    {
        auto in = healthy();
        in.rpm_x10 = 20000u;
        limp_gating_report_etb_problem();
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "ETB acima do limite de falha corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "ETB não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutEtbFault) != 0u, "razão ETB");
        limp_gating_clear_etb_problem();
        r = limp_gating_update(in);
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutEtbFault) == 0u, "clear solta o corte de ETB");
        CHECK_EQ(r.inj_inhibit_mask, 0u, "clear tira a máscara");
        limp_gating_report_etb_problem();
        r = limp_gating_update(in);
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutEtbFault) != 0u,
                   "clear não segura se report vier em seguida");
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "novo report volta a cortar");
    }

    begin();
    {
        boost_cut_map_bar_x100 = 150u;
        auto in = healthy();
        in.map_bar_x100 = 160u;
        const auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "boost corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "boost não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutBoost) != 0u, "razão boost");
        boost_cut_map_bar_x100 = 0u;
    }

    begin();
    {
        auto in = healthy();
        in.inj_duty_cut = true;
        in.inj_duty_pct = 90u;
        const auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "duty corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "duty não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutInjDuty) != 0u, "razão duty");
    }

    begin();
    {
        auto in = healthy();
        in.full_sync = false;
        in.half_sync = false;
        in.half_sync_allows_fuel = false;
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "Hall sem sync corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "sem sync não corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutNoSync) != 0u, "razão sem sync");

        begin();
        in = healthy();
        in.full_sync = false;
        in.half_sync = true;
        in.half_sync_allows_fuel = false;
        r = limp_gating_update(in);
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutNoSync) != 0u,
                   "Hall em HALF_SYNC não libera combustível");
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "Hall HALF_SYNC corta injeção");

        begin();
        in.half_sync_allows_fuel = true;
        r = limp_gating_update(in);
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutNoSync) == 0u,
                   "encoder em HALF_SYNC com a flag pode injetar");
        CHECK_EQ(r.inj_inhibit_mask, 0u, "encoder HALF_SYNC sem outro corte");
    }

    boost_cut_map_bar_x100 = prev_boost;
    lambda_protect_timeout_ms = prev_lam_to;
    begin();
}
void test_ecu_sched_inhibit_masks(void) {
    section("ecu_sched: injection / ignition inhibit masks");
    ecu_sched_test_reset();

    CHECK_EQ(ecu_sched_get_inj_inhibit_mask(), 0u, "inj_inhibit=0 after reset");
    CHECK_EQ(ecu_sched_get_ign_inhibit_mask(), 0u, "ign_inhibit=0 after reset");

    ecu_sched_set_inj_inhibit_mask(0x05u);  // cylinders 0 and 2
    CHECK_EQ(ecu_sched_get_inj_inhibit_mask(), 0x05u, "inj_inhibit=0x05");

    ecu_sched_set_ign_inhibit_mask(0x0Au);  // cylinders 1 and 3
    CHECK_EQ(ecu_sched_get_ign_inhibit_mask(), 0x0Au, "ign_inhibit=0x0A");

    // Restore
    ecu_sched_set_inj_inhibit_mask(0u);
    ecu_sched_set_ign_inhibit_mask(0u);
    CHECK_EQ(ecu_sched_get_inj_inhibit_mask(), 0u, "inj_inhibit cleared");
    CHECK_EQ(ecu_sched_get_ign_inhibit_mask(), 0u, "ign_inhibit cleared");

    section("ecu_sched: prime cannot bypass inj inhibit mask");
    {
        ecu_sched_test_reset();
        uint32_t pins[24] = {};
        ecu_sched_get_pin_counts_u32x24(pins);
        const uint32_t h0 = pins[0];   // INJ1 high count
        const uint32_t h1 = pins[3];   // INJ2 (idx 1 → offset 3)
        const uint32_t h2 = pins[6];
        const uint32_t h3 = pins[9];

        ecu_sched_set_inj_inhibit_mask(0x0Fu);
        ecu_sched_fire_prime_pulse(5000u);
        ecu_sched_get_pin_counts_u32x24(pins);
        CHECK_EQ(pins[0], h0, "prime+mask: INJ1 high count unchanged");
        CHECK_EQ(pins[3], h1, "prime+mask: INJ2 high count unchanged");
        CHECK_EQ(pins[6], h2, "prime+mask: INJ3 high count unchanged");
        CHECK_EQ(pins[9], h3, "prime+mask: INJ4 high count unchanged");

        ecu_sched_set_inj_inhibit_mask(0u);
        ecu_sched_fire_prime_pulse(5000u);
        ecu_sched_get_pin_counts_u32x24(pins);
        CHECK_TRUE(pins[0] > h0, "prime unmasked: INJ1 high count increases");
        CHECK_TRUE(pins[3] > h1, "prime unmasked: INJ2 high count increases");
        CHECK_TRUE(pins[6] > h2, "prime unmasked: INJ3 high count increases");
        CHECK_TRUE(pins[9] > h3, "prime unmasked: INJ4 high count increases");
    }
}

void test_ecu_sched_mspark(void) {
    section("ecu_sched: multi-spark");
    ecu_sched_test_reset();

    CHECK_EQ(ecu_sched_test_get_mspark_count(), 0u, "mspark=0 after reset");

    ecu_sched_set_mspark(2u, 5000u, 18u);
    CHECK_EQ(ecu_sched_test_get_mspark_count(), 2u, "mspark_count=2");

    // Overflow: count > 3 → clamped to 3
    ecu_sched_set_mspark(5u, 5000u, 18u);
    CHECK_TRUE(ecu_sched_test_get_mspark_count() <= 3u, "mspark_count clamped ≤3");

    // Disable
    ecu_sched_set_mspark(0u, 0u, 0u);
    CHECK_EQ(ecu_sched_test_get_mspark_count(), 0u, "mspark disabled");

    // Hard RPM ceiling for multi-spark gate (firmware policy)
    CHECK_EQ(ems::engine::kMsparkRpmCeilingX10, 15000u, "mspark ceiling = 1500 RPM");
    CHECK_TRUE(ems::engine::mspark_max_rpm_x10 <= ems::engine::kMsparkRpmCeilingX10,
               "default mspark gate ≤ 1500 RPM");
}

// O blend 1D só-RPM (eoi_idle_deg/eoi_blend_rpm_lo/hi/default_eoi_lead_deg)
// foi substituído pela tabela EOI 2D RPM×CLT — ver test_fuel_eoi_2d
// (test_fuel.cpp). A parte de sanitize (independente do blend, testa o
// setter direto do scheduler) fica retida aqui.
void test_ecu_sched_eoi_lead_deg_sanitize(void) {
    section("ecu_sched: sanitize aceita EOI até 719 (pré-IVO)");
    ecu_sched_test_reset();
    ecu_sched_set_eoi_lead_deg(719u);
    CHECK_EQ(ecu_sched_test_get_eoi_lead_deg(), 719u, "eoi=719 aceite (clamp estendido)");
    ecu_sched_set_eoi_lead_deg(365u);
    CHECK_EQ(ecu_sched_test_get_eoi_lead_deg(), 365u, "eoi=365 (pré-IVO) aceite");
    ecu_sched_set_eoi_lead_deg(720u);
    CHECK_EQ(ecu_sched_test_get_eoi_lead_deg(), 719u, "eoi=720 clampado a 719");
}

void test_ecu_sched_presync(void) {
    section("ecu_sched: presync enable/mode setters");
    ecu_sched_test_reset();

    // Just verify no crash
    ecu_sched_set_presync_enable(0u);
    ecu_sched_set_presync_enable(1u);
    ecu_sched_set_presync_inj_mode(ECU_PRESYNC_INJ_SIMULTANEOUS);
    ecu_sched_set_presync_inj_mode(ECU_PRESYNC_INJ_SEMI_SEQUENTIAL);
    ecu_sched_set_presync_ign_mode(ECU_PRESYNC_IGN_WASTED_SPARK);
    ecu_sched_fire_prime_pulse(5000u);  // prime pulse: no crash with valid pw
    CHECK_TRUE(true, "presync setters and prime_pulse 5000: no crash");

    // ecu_sched_fire_prime_pulse edge cases:
    // pw=0 → guard: early return (no crash)
    ecu_sched_fire_prime_pulse(0u);
    CHECK_TRUE(true, "fire_prime_pulse(0): no crash (early return)");

    // pw > 30000 → clamped to 30000 (no crash, clamp happens internally)
    ecu_sched_fire_prime_pulse(100000u);
    CHECK_TRUE(true, "fire_prime_pulse(100000): no crash (clamped to 30ms)");
}

void test_ecu_sched_dwell_watchdog(void) {
    section("ecu_sched: dwell watchdog");
    ecu_sched_test_reset();

    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 0u, "watchdog_count=0 at start");
    // Calling watchdog with no armed dwell should be a no-op
    ecu_sched_dwell_watchdog();
    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 0u, "watchdog_count=0 with no armed coil");
}

// ============================================================================
// QUICK CRANK
// ============================================================================

void test_ecu_sched_hardware_init(void) {
    section("ecu_sched: ECU_Hardware_Init runs without crash");
    // ECU_Hardware_Init writes to TIM2/TIM1/GPIO mock registers (file-scope statics
    // in ecu_sched.cpp, not externally observable). Only testable behavior:
    //   1. No crash.
    //   2. Angle table cleared — ecu_sched_test_angle_table_size()=0 after init.
    //   3. Diagnostic counters cleared.
    ECU_Hardware_Init();
    CHECK_EQ(ecu_sched_test_angle_table_size(), 0u,
             "angle table empty after ECU_Hardware_Init");
    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 0u,
             "dwell_watchdog_count=0 after ECU_Hardware_Init");
    CHECK_TRUE(true, "ECU_Hardware_Init: no crash");
}

void test_ecu_sched_ccr_write(void) {
    section("ecu_sched: arm_channel inserts event into TIM5 queue on DWELL_START");

    // Scheduler now uses TIM5-based absolute-timestamp event queue + GPIO BSRR.
    // TIM1 CCRs are no longer written by arm_channel.
    // Verify: after firing 13 teeth, at least one event is in the TIM5 queue.
    ecu_sched_test_reset();
    ecu_sched_set_advance_x10(150);
    ecu_sched_set_dwell_ticks(140625u);
    ecu_sched_set_inj_pw_ticks(125000u);
    ecu_sched_set_eoi_lead_deg(60u);
    g_ckp_cap = 0u;
    ckp_reach_full_sync();  // angle table built at FULL_SYNC gap

    // Events fire when specific teeth match angle table entries — not at tooth 0.
    // Fire 57 normals (tooth_index 1..57); 58 without gap would LOSS (no wrap).
    for (uint32_t i = 0u; i < 57u; ++i) { ckp_fire(kNormalPeriod); }
    CHECK_TRUE(ecu_sched_test_get_evt_count() > 0u ||
               ecu_sched_test_get_tim5_ccr3() > 0u,
               "at least one event in TIM5 queue after full revolution");
}

void test_ecu_sched_late_events(void) {
    section("ecu_sched: small delta events are queued with minimum delay");

    // Scheduler now uses TIM5 absolute-timestamp queue. Events with very small
    // delta use a minimum delay (STM32_MIN_COMPARE_LEAD_TICKS) instead
    // of being rejected. The old g_late_event_count path is no longer reached.
    // Verify: with advance=0 (delta≈0 at tooth 0), events still reach the queue.
    ecu_sched_test_reset();
    ecu_sched_set_advance_x10(0);
    ecu_sched_set_dwell_ticks(140625u);
    ecu_sched_set_inj_pw_ticks(125000u);
    ecu_sched_set_eoi_lead_deg(60u);
    g_ckp_cap = 0u;
    ckp_reach_full_sync();
    // Events were inserted (with minimum delay) even for near-zero delta.
    CHECK_TRUE(ecu_sched_test_get_evt_count() > 0u ||
               ecu_sched_test_get_tim5_ccr3() > 0u,
               "events queued with minimum delay when delta~=0");
}

// Golden identity checks (plan verification): min-lead timestamp formula, angle
// table shape, sorted queue order — no soft "count>0" only.
void test_ecu_sched_golden_min_lead_timestamp(void) {
    section("ecu_sched golden: min-lead insert timestamp (not STATUS late)");
    // STM32_MIN_COMPARE_LEAD_TICKS = 125 @ 62.5 MHz (2 µs).
    // ECU_SCHED_US_TO_TICKS(1) = 62 < 125 → OFF event must land at now+125.
    // Min-lead is a schedule safety policy — does NOT increment g_late_event_count
    // (that bit is reserved for dispatch path-2 true misses).
    constexpr uint32_t kNow = 100000u;
    constexpr uint32_t kMinLead = 125u;
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(kNow);
    const uint32_t late0 = ecu_sched_test_get_late_event_count();
    ecu_sched_test_pulse_inj(0u, 1u);  // 1 µs PW → short delta → min-lead
    CHECK_TRUE(ecu_sched_test_get_evt_count() >= 1u, "OFF event queued");
    uint32_t ts = 0u;
    uint8_t ch = 0u, high = 0xffu;
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, &ch, &high), 1u, "peek head event");
    CHECK_EQ(ts, kNow + kMinLead, "min-lead timestamp = TIM5_CNT + 125");
    CHECK_EQ(high, 0u, "OFF event is low");
    CHECK_EQ(ch, ECU_CH_INJ1, "INJ1 channel id unchanged");
    CHECK_EQ(ecu_sched_test_get_late_event_count(), late0,
             "min-lead does not sticky-inflate late_event_count");
}

void test_ecu_sched_golden_dispatch_past_counts_late(void) {
    section("ecu_sched golden: path-2 tight re-arm increments late_event_count");
    // path-2: after due-loop, next event is already past or ≤16 ticks ahead.
    // Queue OFF far out, then set CNT to ts-5 so due-loop skips (still future)
    // and re-arm loop takes path-2 (5 ≤ 16).
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(1000u);
    ecu_sched_test_pulse_inj(0u, 1000u);  // OFF ~ now+62500
    uint32_t ts = 0u;
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, nullptr, nullptr), 1u, "have event");
    const uint32_t late0 = ecu_sched_test_get_late_event_count();
    ecu_sched_test_set_tim5_cnt(ts - 5u);  // 5 ticks before → path-2
    ecu_sched_evt_dispatch();
    CHECK_TRUE(ecu_sched_test_get_late_event_count() > late0,
               "path-2 tight re-arm increments late_event_count");
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "event consumed");
}

void test_ecu_sched_golden_far_target_timestamp(void) {
    section("ecu_sched golden: far target uses exact delta (no min-lead)");
    constexpr uint32_t kNow = 50000u;
    constexpr uint32_t kPwUs = 1000u;  // 1 ms → 62500 ticks @ 62.5 MHz
    constexpr uint32_t kExpectedDelta = (kPwUs * 125u) / 2u;  // ECU_SCHED_US_TO_TICKS
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(kNow);
    const uint32_t late0 = ecu_sched_test_get_late_event_count();
    ecu_sched_test_pulse_inj(1u, kPwUs);
    uint32_t ts = 0u;
    uint8_t ch = 0u, high = 0xffu;
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, &ch, &high), 1u, "peek OFF event");
    CHECK_EQ(ts, kNow + kExpectedDelta, "timestamp = now + exact PW ticks");
    CHECK_EQ(ch, ECU_CH_INJ2, "INJ2 channel");
    CHECK_EQ(high, 0u, "OFF");
    CHECK_EQ(ecu_sched_test_get_late_event_count(), late0,
             "no late count when delta >= min-lead");
}

void test_ecu_sched_golden_queue_sorted(void) {
    section("ecu_sched golden: queue stays sorted by timestamp");
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(1000u);
    // Two pulses with different PW → two OFF times; queue must be ascending.
    ecu_sched_test_pulse_inj(0u, 2000u);  // later OFF
    ecu_sched_test_set_tim5_cnt(1000u);   // same now for second arm
    ecu_sched_test_pulse_inj(1u, 500u);   // earlier OFF
    const uint8_t n = ecu_sched_test_get_evt_count();
    CHECK_TRUE(n >= 2u, "at least two OFF events");
    uint32_t prev = 0u;
    for (uint8_t i = 0u; i < n; ++i) {
        uint32_t ts = 0u;
        CHECK_EQ(ecu_sched_test_get_evt(i, &ts, nullptr, nullptr), 1u, "peek evt");
        if (i > 0u) {
            CHECK_TRUE(ts >= prev, "queue non-decreasing timestamps");
        }
        prev = ts;
    }
}

void test_ecu_sched_golden_seq_angle_table_size(void) {
    section("ecu_sched golden: sequential table = DWELL/SPARK/INJ_ON per cylinder");
    // INJ_OFF is queued in time (ON + PW ticks), never from the table.
    // A DWELL whose arming window spans tooth 0 is listed twice (natural
    // point + rebuild point; the hook de-duplicates) → 4..8 DWELL entries.
    ecu_sched_test_reset();
    ecu_sched_set_mspark(0u, 0u, 18u);
    ecu_sched_set_advance_x10(150);
    ecu_sched_set_dwell_ticks(140625u);
    ecu_sched_set_inj_pw_ticks(125000u);
    ecu_sched_set_eoi_lead_deg(60u);
    g_ckp_cap = 0u;
    ckp_reach_full_sync();
    ckp_test_set_cmp_confirms(2u);
    ckp_feed_n_then_gap(kWheelNormalTeeth);  // rebuild sequential at gap
    CHECK_EQ(ecu_sched_is_sequential(), 1u, "sequential table active");
    uint8_t n_dwell = 0u, n_spark = 0u, n_inj_on = 0u, n_other = 0u;
    for (uint8_t i = 0u; i < ecu_sched_test_angle_table_size(); ++i) {
        uint8_t tooth = 0, ch = 0, action = 0, phase = 0;
        uint16_t off = 0;
        CHECK_EQ(ecu_sched_test_get_angle_event(i, &tooth, &off, &ch, &action, &phase),
                 1u, "event valid");
        CHECK_TRUE(tooth <= 57u, "arming tooth is a real tooth");
        if (action == ECU_ACT_DWELL_START) { ++n_dwell; }
        else if (action == ECU_ACT_SPARK) { ++n_spark; }
        else if (action == ECU_ACT_INJ_ON) { ++n_inj_on; }
        else { ++n_other; }
    }
    CHECK_TRUE(n_dwell >= 4u && n_dwell <= 8u, "4..8 dwell entries");
    CHECK_EQ(n_spark, 4u, "4 sparks");
    CHECK_EQ(n_inj_on, 4u, "4 inj on");
    CHECK_EQ(n_other, 0u, "no INJ_OFF in the table");
    CHECK_EQ(ecu_sched_test_get_cycle_schedule_drop_count(), 0u, "no angle-table drops");
}

// Multi-spark extras are queued in time when the primary SPARK is armed.
void test_ecu_sched_mspark_angle_table_margin(void) {
    section("ecu_sched: multi-spark queues extra dwell/spark pairs");
    ecu_sched_test_reset();
    ecu_sched_set_mspark(2u, 1000u, 18u);  // 2 extras, short inter-dwell
    ecu_sched_set_advance_x10(300);        // window = 30+18 = 48°
    ecu_sched_set_dwell_ticks(140625u);
    ecu_sched_set_inj_pw_ticks(125000u);
    ecu_sched_set_eoi_lead_deg(60u);
    g_ckp_cap = 0u;
    ckp_reach_full_sync();
    ckp_test_set_cmp_confirms(2u);
    ckp_feed_n_then_gap(kWheelNormalTeeth);
    ecu_sched_test_reset_ccr();
    ckp_feed_n_then_gap(kWheelNormalTeeth);  // one revolution armed, nothing dispatched
    uint8_t n_dwell = 0u, n_spark = 0u;
    for (uint8_t i = 0u; i < ecu_sched_test_get_evt_count(); ++i) {
        uint32_t ts = 0; uint8_t ch = 0, high = 0;
        ecu_sched_test_get_evt(i, &ts, &ch, &high);
        if (ch == ECU_CH_IGN1 || ch == ECU_CH_IGN2 || ch == ECU_CH_IGN3 || ch == ECU_CH_IGN4) {
            if (high != 0u) { ++n_dwell; } else { ++n_spark; }
        }
    }
    CHECK_TRUE(n_spark >= 3u && n_spark % 3u == 0u, "each spark armed comes with 2 extras");
    CHECK_EQ(n_dwell, n_spark, "dwell/spark pairs balanced");
}

void test_ecu_sched_golden_dispatch_identity(void) {
    section("ecu_sched golden: dispatch fires head GPIO order (channel, high)");
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(1000u);
    ecu_sched_test_pulse_inj(0u, 1000u);  // OFF at 1000+62500
    // Make event due and dispatch.
    uint32_t ts = 0u;
    uint8_t ch = 0u, high = 0xffu;
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts, &ch, &high), 1u, "have event");
    const uint8_t n0 = ecu_sched_test_get_evt_count();
    ecu_sched_test_set_tim5_cnt(ts);  // CNT == timestamp → due
    ecu_sched_evt_dispatch();
    CHECK_EQ(ecu_sched_test_get_evt_count(), static_cast<uint32_t>(n0 - 1u),
             "one event consumed by dispatch");
    // Pin counters: INJ1 pin index 0 — OFF is low transition after force ON.
    // At least one high and one low counted for pin 0 path (force ON + OFF).
    uint32_t pins[24];
    ecu_sched_get_pin_counts_u32x24(pins);
    CHECK_TRUE(pins[0] >= 1u, "INJ1 high_count >= 1 after force ON");
    CHECK_TRUE(pins[1] >= 1u, "INJ1 low_count >= 1 after OFF dispatch");
}

void test_ecu_sched_dwell_watchdog_fires(void) {
    section("ecu_sched: dwell watchdog fires after 1.4x dwell ticks");

    // Direct path: force dwell HIGH + queue SPARK without dispatching SPARK.
    // Watchdog must stay armed across SPARK *arm* (only pin LOW / trip release it)
    // so a lost SPARK cannot leave the coil charged indefinitely.
    const uint32_t kNow = 1000u;
    const uint32_t kDwellUs = 3000u;  // 3 ms → 187500 ticks @ 62.5 MHz
    const uint32_t kDwellTicks = (kDwellUs * 125u) / 2u;
    const uint32_t kWdogTicks = (kDwellTicks * 7u) / 5u;  // 1.4×
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(kNow);
    ecu_sched_test_pulse_ign(0u, kDwellUs);  // cyl0 HIGH + SPARK queued, wdog armed

    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 0u,
             "pre-cond: wdog_count=0 before threshold");
    // Still within window — no trip
    ecu_sched_test_set_tim5_cnt(kNow + kWdogTicks - 1u);
    ecu_sched_dwell_watchdog();
    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 0u,
             "watchdog silent inside 1.4× dwell");
    // Past 1.4× dwell with SPARK still only queued → force pin LOW
    ecu_sched_test_set_tim5_cnt(kNow + kWdogTicks + 1u);
    ecu_sched_dwell_watchdog();
    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 1u,
             "dwell watchdog fires: elapsed > 1.4× dwell (lost-SPARK backstop)");
    ecu_sched_dwell_watchdog();
    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 1u, "watchdog fires only once per arm");
}

void test_ecu_sched_watchdog_poll_independent_of_main_loop(void) {
    section("ecu_sched: watchdog_poll (hook do SysTick) solta bobina e injetor sem o laço principal");

    const uint32_t kNow = 1000u;
    const uint32_t kDwellUs = 3000u;
    const uint32_t kDwellTicks = (kDwellUs * 125u) / 2u;
    const uint32_t kWdogTicks = (kDwellTicks * 7u) / 5u;
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(kNow);
    ecu_sched_test_pulse_ign(0u, kDwellUs);   // bobina 0 em HIGH, SPARK só enfileirado
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 1u, "pré-cond: bobina 0 HIGH");

    ecu_sched_test_set_tim5_cnt(kNow + kWdogTicks - 1u);
    ecu_sched_watchdog_poll();
    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 0u, "poll silencioso dentro de 1,4x dwell");
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 1u, "bobina ainda HIGH dentro da janela");

    // Sem nenhuma chamada a ecu_sched_dwell_watchdog()/inj_watchdog() do laço principal.
    ecu_sched_test_set_tim5_cnt(kNow + kWdogTicks + 1u);
    ecu_sched_watchdog_poll();
    CHECK_EQ(ecu_sched_dwell_watchdog_count(), 1u, "poll dispara o watchdog de dwell");
    CHECK_EQ(ecu_sched_test_ign_pin_level(0u), 0u, "bobina 0 forçada a LOW pelo poll");

    // Injetor aberto sem INJ_OFF: backstop de 36 ms (pulso forçado).
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(kNow);
    ecu_sched_test_pulse_inj(0u, 30000u);
    ecu_sched_test_drop_queued_events();     // perde o INJ_OFF enfileirado
    const uint32_t inj0 = ecu_sched_inj_watchdog_count();
    ecu_sched_test_set_tim5_cnt(kNow + (40000u * 125u) / 2u);
    ecu_sched_watchdog_poll();
    CHECK_EQ(ecu_sched_inj_watchdog_count(), inj0 + 1u, "poll dispara o watchdog do injetor");
}

void test_ecu_sched_inj_watchdog_fires(void) {
    section("ecu_sched: injector open watchdog fires after timeout (lost INJ_OFF)");

    // Force INJ HIGH without OFF (simulate queue drop of OFF). force_output path
    // uses hard 36 ms timeout.
    const uint32_t kNow = 5000u;
    const uint32_t kHardTicks = (36000u * 125u) / 2u;  // 36 ms @ 62.5 MHz
    ecu_sched_test_reset();
    ecu_sched_test_set_tim5_cnt(kNow);
    // test_pulse schedules OFF — fire raw force path via test pulse then clear OFF
    // by advancing past OFF without dispatch: use pulse then wipe queue.
    ecu_sched_test_pulse_inj(0u, 3000u);  // ON + OFF queued
    // Drop OFF from queue by resetting event queue only, keep pin state via
    // another open: re-force through pulse then zero events after arm.
    // Simpler: pulse with PW, discard OFF by resetting CCR/queue after ON.
    {
        // Re-open: force via second pulse; then clear queue so OFF never runs.
        ecu_sched_test_reset_ccr();
        // Pin may be LOW after reset_ccr — re-open with pulse and immediately
        // drop all events (lost OFF).
        ecu_sched_test_set_tim5_cnt(kNow);
        ecu_sched_test_pulse_inj(0u, 5000u);
        // Wipe queue: OFF is gone, pin still HIGH from force_output.
        ecu_sched_test_reset_ccr();
    }
    CHECK_EQ(ecu_sched_inj_watchdog_count(), 0u, "pre: inj wdog count=0");
    ecu_sched_test_set_tim5_cnt(kNow + kHardTicks - 1u);
    ecu_sched_inj_watchdog();
    CHECK_EQ(ecu_sched_inj_watchdog_count(), 0u, "silent inside hard timeout");
    ecu_sched_test_set_tim5_cnt(kNow + kHardTicks + 1u);
    ecu_sched_inj_watchdog();
    CHECK_EQ(ecu_sched_inj_watchdog_count(), 1u,
             "inj watchdog fires: pin HIGH past hard timeout without OFF");
    ecu_sched_inj_watchdog();
    CHECK_EQ(ecu_sched_inj_watchdog_count(), 1u, "inj wdog fires once per open");
}

void test_ecu_sched_presync_table(void) {
    section("ecu_sched: presync table built at natural gap rev boundary (no CMP)");

    // Rev boundary is tooth_index reset by an accepted gap (not a phantom wrap
    // past 57). With no CMP, FULL_SYNC still uses presync / wasted builders.
    ecu_sched_test_reset();
    ecu_sched_set_advance_x10(100);
    ecu_sched_set_dwell_ticks(140625u);
    ecu_sched_set_inj_pw_ticks(125000u);
    ecu_sched_set_eoi_lead_deg(60u);
    ckp_test_reset(); g_ckp_cap = 0u;

    ckp_feed_n_then_gap(kWheelNormalTeeth);   // → HALF_SYNC (no rev_boundary yet: prev_tooth=0)
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::HALF_SYNC), "pre-cond: HALF_SYNC");

    // 57 normals then gap → FULL_SYNC, tooth_index=0, rev_boundary → presync table
    // (cmp_confirms < 2 → wasted/presync path).
    for (uint32_t i = 0u; i < kWheelNormalTeeth; ++i) { ckp_fire(kNormalPeriod); }
    ckp_fire(kGapPeriod);
    CHECK_EQ(static_cast<uint8_t>(ckp_snapshot().state),
             static_cast<uint8_t>(SyncState::FULL_SYNC), "post-gap: FULL_SYNC");
    const uint8_t tsz = ecu_sched_test_angle_table_size();
    CHECK_TRUE(tsz > 0u, "presync angle table populated after gap rev boundary");

    // Presync events use ECU_PHASE_ANY (= 2) so they fire on every revolution
    bool found_any = false;
    for (uint8_t i = 0u; i < tsz; ++i) {
        uint8_t tooth, ch, action, phase;
        uint16_t frac;
        if (ecu_sched_test_get_angle_event(i, &tooth, &frac, &ch, &action, &phase) != 0u) {
            if (phase == ECU_PHASE_ANY) { found_any = true; }
        }
    }
    CHECK_TRUE(found_any, "at least one presync event uses ECU_PHASE_ANY");

    // Presync = wasted spark per pair (0↔3, 2↔1): every coil gets its own
    // DWELL_START + SPARK. Per-cylinder spark ANGLES are verified end-to-end
    // by make precision-test ("no cam" scenarios).
    uint8_t n_ign = 0u;
    for (uint8_t i = 0u; i < tsz; ++i) {
        uint8_t tooth, ch, action, phase;
        uint16_t frac;
        if (ecu_sched_test_get_angle_event(i, &tooth, &frac, &ch, &action, &phase) != 0u) {
            if (action == ECU_ACT_DWELL_START || action == ECU_ACT_SPARK) { ++n_ign; }
        }
    }
    CHECK_TRUE(n_ign >= 8u, "presync table: DWELL_START + SPARK for each of 4 coils");
}

// ============================================================================
// CKP — FASE 3 (prime_on_tooth, snap fields, tooth_index, phase_A toggle)
// ============================================================================

static constexpr uint32_t kCrankPeriod = 100000u;  // rpm_x10 = 6250 < 7000 (cranking)


// ============================================================================
// limp_gating — histereses, timers, PROTECT por família, sobretemperatura, diag
// ============================================================================

void test_limp_gating_hysteresis_and_protect(void) {
    section("limp_gating: histereses, timers de óleo, overtemp, diag e PROTECT por família");
    using namespace ems::engine;

    const uint16_t prev_boost = boost_cut_map_bar_x100;
    const uint16_t prev_oil_min = oil_min_after_start_bar_x1000;
    const uint16_t prev_lam_to = lambda_protect_timeout_ms;
    const uint32_t prev_rev = rev_limit_rpm_x10;
    const uint32_t prev_rev_win = rev_limit_soft_window_x10;
    boost_cut_map_bar_x100 = 0u;
    oil_min_after_start_bar_x1000 = 0u;
    lambda_protect_timeout_ms = 0u;
    rev_limit_rpm_x10 = 70000u;          // 7000 RPM
    rev_limit_soft_window_x10 = 2000u;   // janela de 200 RPM: volta a injetar em <= 6800 RPM

    auto healthy = []() {
        LimpGatingInputs in{};
        in.rpm_x10 = 8000u;
        in.map_bar_x100 = 40u;
        in.clt_degc_x10 = 900;
        in.oil_press_bar_x1000 = 4000u;
        in.lambda_x1000 = 1000u;
        in.lambda_valid = true;
        in.lambda_target_x1000 = 1000u;
        in.tps_pct_x10 = 100u;
        in.full_sync = true;
        in.now_ms = 5000u;
        in.inj_duty_pct = 10u;
        return in;
    };
    auto begin = []() {
        limp_gating_test_reset();
        spark_skip_reset();
        ecu_sched_test_reset();
    };

    // ── Rev limit: corta no hard, segura dentro da janela, solta abaixo do resume ──
    begin();
    {
        auto in = healthy();
        in.rpm_x10 = 70000u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "rev: corta ao atingir o hard");
        in.rpm_x10 = 69000u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "rev: dentro da janela (acima do resume) segue cortado");
        in.rpm_x10 = 68001u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "rev: 1 acima do resume segue cortado");
        in.rpm_x10 = 68000u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "rev: no resume (hard - janela) libera");
        in.rpm_x10 = 69000u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "rev: depois de liberar, dentro da janela NÃO recorta (só rearma no hard)");
        in.rpm_x10 = 70000u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "rev: rearma ao atingir o hard de novo");
    }

    // ── Boost cut: histerese de kBoostCutHystBarX100 e corte desligado em 0 ──
    begin();
    {
        boost_cut_map_bar_x100 = 150u;
        auto in = healthy();
        in.map_bar_x100 = 151u;
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "boost: acima do limite corta");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutBoost) != 0u, "boost: razão publicada");
        in.map_bar_x100 = static_cast<uint16_t>(150u - kBoostCutHystBarX100 + 5u);   // dentro da histerese
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "boost: dentro da histerese segue cortado");
        in.map_bar_x100 = static_cast<uint16_t>(150u - kBoostCutHystBarX100 - 1u);   // abaixo da histerese
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "boost: abaixo da histerese libera");

        in.map_bar_x100 = 151u;
        limp_gating_update(in);
        boost_cut_map_bar_x100 = 0u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "boost: limite 0 desliga o corte (e solta o latch)");
    }

    // ── Duty do injetor: arma por inj_duty_cut, segura enquanto duty >= kInjDutyResumePct ──
    begin();
    {
        auto in = healthy();
        in.inj_duty_cut = true;
        in.inj_duty_pct = 95u;
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "duty: corte armado");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutInjDuty) != 0u, "duty: razão publicada");
        in.inj_duty_cut = false;
        in.inj_duty_pct = static_cast<uint8_t>(kInjDutyResumePct + 5u);
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "duty: sem o gatilho mas ainda alto segue segurando");
        in.inj_duty_pct = static_cast<uint8_t>(kInjDutyResumePct - 1u);
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "duty: abaixo do resume libera");
    }

    // ── Óleo: janela após a partida e timeout em funcionamento ──
    begin();
    {
        oil_min_after_start_bar_x1000 = 1000u;
        auto in = healthy();
        in.rpm_x10 = kOilProtectRpmX10 + 1000u;
        in.oil_press_bar_x1000 = 200u;        // baixa
        in.now_ms = 1000u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "óleo: 1º tick só marca o início");
        in.now_ms = 1000u + kOilRunningTimeoutMs - 1u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "óleo baixo: ainda antes do timeout de funcionamento");
        in.now_ms = 1000u + kOilRunningTimeoutMs;
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "óleo baixo por kOilRunningTimeoutMs corta injeção");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutOilPress) != 0u, "óleo: razão publicada");
        in.oil_press_bar_x1000 = 3000u;       // pressão voltou
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "óleo: pressão normal libera");

        // Sem pressão desde a partida: corta depois de kOilAfterStartTimeoutMs.
        begin();
        in = healthy();
        in.rpm_x10 = 8000u;                   // abaixo de kOilProtectRpmX10: só vale a janela após a partida
        in.oil_press_bar_x1000 = 100u;
        in.now_ms = 2000u;
        limp_gating_update(in);
        in.now_ms = 2000u + kOilAfterStartTimeoutMs + 1u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "óleo sem subir após a partida corta");

        // Com a pressão chegando dentro da janela, não corta.
        begin();
        in = healthy();
        in.rpm_x10 = 8000u;
        in.oil_press_bar_x1000 = 100u;
        in.now_ms = 2000u;
        limp_gating_update(in);
        in.now_ms = 3000u;
        in.oil_press_bar_x1000 = 1500u;       // subiu dentro da janela
        limp_gating_update(in);
        in.now_ms = 2000u + kOilAfterStartTimeoutMs + 1u;
        in.oil_press_bar_x1000 = 100u;        // caiu depois, mas abaixo de kOilProtectRpmX10 (sem timer de funcionamento)
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "óleo que subiu na janela não corta após a partida");
        oil_min_after_start_bar_x1000 = 0u;
    }

    // ── Sobretemperatura (SEG-2): corta em qualquer rpm a marchar, inclusive ralenti;
    //    não corta em cranking (partida a quente). Limiar de rpm do óleo não se aplica. ──
    begin();
    {
        auto in = healthy();
        in.overtemp_crit = true;
        in.rpm_x10 = 8000u;       // ralenti: comportamento antigo só cortava >1500 rpm
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "overtemp: corta injeção mesmo ao ralenti");
        CHECK_EQ(r.ign_inhibit_mask, 0x0Fu, "overtemp: corta também a faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutOvertemp) != 0u, "overtemp: razão de combustível");
        CHECK_TRUE((g_spark_cut_reasons & kSparkCutOvertemp) != 0u, "overtemp: razão de faísca");
        in.cranking = true;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "overtemp: não corta em cranking");
        in.cranking = false;
        in.overtemp_crit = false;
        r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0u, "overtemp: cessou → injeção liberada (máscara volta a 0)");
        CHECK_EQ(r.ign_inhibit_mask, 0u, "overtemp: cessou → faísca liberada (máscara volta a 0)");
        CHECK_EQ(g_fuel_cut_reasons, 0u, "overtemp: razões limpas ao sair do corte");
    }

    // ── Diag crítico e limp por RPM ──
    begin();
    {
        auto in = healthy();
        in.diag_critical = true;
        auto r = limp_gating_update(in);
        CHECK_EQ(r.inj_inhibit_mask, 0x0Fu, "diag crítico corta injeção");
        CHECK_EQ(r.ign_inhibit_mask, 0x0Fu, "diag crítico corta faísca");
        CHECK_TRUE(r.fuel_protect_cut, "diag crítico conta como fuel_protect");

        begin();
        in = healthy();
        in.limp_rpm_cut = true;
        r = limp_gating_update(in);
        CHECK_EQ(r.ign_inhibit_mask, 0x0Fu, "limp por rpm corta faísca");
        CHECK_TRUE((g_fuel_cut_reasons & kFuelCutLimpRpm) != 0u, "limp por rpm: razão de combustível");
        CHECK_TRUE((g_spark_cut_reasons & kSparkCutLimpRpm) != 0u, "limp por rpm: razão de faísca");
    }

    // ── PROTECT: cada bit desliga só a sua família ──
    {
        struct Case { uint16_t bit; const char* name; };
        const Case cases[] = {
            {kProtectDisDiag,    "diag"},
            {kProtectDisLimpRpm, "limp rpm"},
            {kProtectDisOvertemp, "overtemp"},
            {kProtectDisRail,    "rail"},
            {kProtectDisOil,     "óleo (falha de sensor)"},
        };
        for (const Case& c : cases) {
            begin();
            auto in = healthy();
            in.diag_critical = (c.bit == kProtectDisDiag);
            in.limp_rpm_cut = (c.bit == kProtectDisLimpRpm);
            in.overtemp_crit = (c.bit == kProtectDisOvertemp);
            if (in.overtemp_crit) { in.rpm_x10 = kOilProtectRpmX10 + 1000u; }   // overtemp só corta acima desse rpm
            in.fuel_press_fault = (c.bit == kProtectDisRail);
            in.oil_fault = (c.bit == kProtectDisOil);
            CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, c.name);
            limp_gating_set_protect_disable(c.bit);
            auto r = limp_gating_update(in);
            CHECK_EQ(r.inj_inhibit_mask, 0u, "PROTECT desliga o corte da família");
            CHECK_EQ(r.ign_inhibit_mask, 0u, "PROTECT: faísca também liberada");
            limp_gating_set_protect_disable(0u);
        }

        // Boost e duty têm o seu próprio bit.
        begin();
        boost_cut_map_bar_x100 = 150u;
        auto in = healthy();
        in.map_bar_x100 = 200u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "boost sem PROTECT corta");
        limp_gating_set_protect_disable(kProtectDisBoost);
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "PROTECT boost desliga o corte de boost");
        limp_gating_set_protect_disable(0u);

        begin();
        in = healthy();
        in.inj_duty_cut = true;
        in.inj_duty_pct = 95u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "duty sem PROTECT corta");
        limp_gating_set_protect_disable(kProtectDisInjDuty);
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "PROTECT duty desliga o corte de duty");
        limp_gating_set_protect_disable(0u);

        // Falha fatal, flood e rev limit NUNCA entram no PROTECT.
        begin();
        in = healthy();
        in.flood_clear = true;
        limp_gating_set_protect_disable(kProtectDisWritable);
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "flood não é desligável pelo PROTECT");
        begin();
        in = healthy();
        in.rpm_x10 = 70000u;
        limp_gating_set_protect_disable(kProtectDisWritable);
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0x0Fu, "rev limit não é desligável pelo PROTECT");
        limp_gating_set_protect_disable(0u);
    }

    // ── Exceções da partida: em cranking, falha de óleo não corta ──
    begin();
    {
        auto in = healthy();
        in.oil_fault = true;
        in.cranking = true;
        in.rpm_x10 = 3000u;
        CHECK_EQ(limp_gating_update(in).inj_inhibit_mask, 0u, "cranking: falha de óleo ainda não corta");
    }

    boost_cut_map_bar_x100 = prev_boost;
    oil_min_after_start_bar_x1000 = prev_oil_min;
    lambda_protect_timeout_ms = prev_lam_to;
    rev_limit_rpm_x10 = prev_rev;
    rev_limit_soft_window_x10 = prev_rev_win;
    limp_gating_set_protect_disable(0u);
    begin();
}

void test_ecu_sched_queue_across_tim5_wrap(void) {
    section("ecu_sched: a fila de eventos atravessa o wrap de 32 bits do TIM5 (~68,7 s)");
    ecu_sched_test_reset();
    ecu_sched_set_ign_inhibit_mask(0u);

    auto lows = [] {
        uint32_t v[24] = {};
        ecu_sched_get_pin_counts_u32x24(v);
        uint32_t n = 0u;
        for (uint8_t i = 0u; i < 8u; ++i) { n += v[i * 3u + 1u]; }
        return n;
    };

    constexpr uint32_t kStart = 0xFFFFF000u;           // 4096 ticks antes do wrap
    ecu_sched_test_set_tim5_cnt(kStart);
    ecu_sched_test_pulse_inj(0u, 1000u);               // INJ_OFF em +1 ms = +62500 ticks (cruza o wrap)
    ecu_sched_test_pulse_ign(1u, 3000u);               // SPARK em +3 ms = +187500 ticks (cruza o wrap)
    CHECK_EQ(ecu_sched_test_get_evt_count(), 2u, "dois eventos enfileirados");

    uint32_t ts0 = 0u, ts1 = 0u;
    uint8_t ch = 0xFFu, high = 1u;
    CHECK_EQ(ecu_sched_test_get_evt(0u, &ts0, &ch, &high), 1u, "evento 0 presente");
    CHECK_EQ(ecu_sched_test_get_evt(1u, &ts1, &ch, &high), 1u, "evento 1 presente");
    // Os dois alvos já passaram do wrap (valem pouco numericamente), mas a ordem é a do tempo real.
    CHECK_TRUE(ts0 < kStart && ts1 < kStart, "ambos os alvos cruzaram o wrap (valores pequenos)");
    CHECK_TRUE(static_cast<int32_t>(ts1 - ts0) > 0, "ordem preservada pela comparação assinada: o mais cedo vem primeiro");

    const uint32_t lows0 = lows();

    // Antes de qualquer alvo e ainda antes do wrap: nada dispara. Uma comparação sem sinal dispararia
    // agora, porque os alvos (pequenos) seriam "menores" que o contador (perto de 0xFFFFFFFF).
    ecu_sched_test_set_tim5_cnt(kStart + 100u);
    ecu_sched_evt_dispatch();
    CHECK_EQ(ecu_sched_test_get_evt_count(), 2u, "antes do wrap e dos alvos: nada dispara");
    CHECK_EQ(lows(), lows0, "nenhum pino mudou");

    // Depois do wrap, entre os dois alvos (+1,1 ms): só o INJ_OFF vence.
    ecu_sched_test_set_tim5_cnt(70000u);
    ecu_sched_evt_dispatch();
    CHECK_EQ(ecu_sched_test_get_evt_count(), 1u, "após o wrap, só o 1º evento disparou");
    CHECK_EQ(lows(), lows0 + 1u, "INJ_OFF levou o pino a LOW");

    // Depois do segundo alvo: o SPARK dispara.
    ecu_sched_test_set_tim5_cnt(200000u);
    ecu_sched_evt_dispatch();
    CHECK_EQ(ecu_sched_test_get_evt_count(), 0u, "fila vazia depois do 2º evento");
    CHECK_EQ(lows(), lows0 + 2u, "SPARK levou a bobina a LOW");
    ecu_sched_test_reset();
}
