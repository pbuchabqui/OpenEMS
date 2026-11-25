// End-to-end tests of one 2 ms engine-control step (engine_calc_step): from
// sensors and calibration tables to what reaches the scheduler. The expected
// values come from physics written out here, not from the code under test.
#include "test/harness.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "drv/ckp.h"
#include "drv/sensors.h"
#include "engine/calibration.h"
#include "engine/ecu_sched.h"
#include "engine/engine_calc.h"
#include "engine/ecu_sched_internal.h"
#include "engine/xtau_autocalib.h"
#include "engine/engine_config.h"
#include "engine/fuel_calc.h"
#include "engine/fuel_trim.h"
#include "engine/ign_calc.h"
#include "engine/limp_gating.h"
#include "engine/cut_reason.h"
#include "engine/map_estimator.h"
#include "engine/quick_crank.h"
#include "engine/spark_skip.h"
#include "engine/table3d.h"
#include "engine/transient_fuel.h"

using namespace ems::engine;

namespace {

struct Saved {
    uint8_t ve[kTableAxisSize][kTableAxisSize];
    int16_t lam[kTableAxisSize][kTableAxisSize];
    int8_t spk[kTableAxisSize][kTableAxisSize];
};
Saved g_saved;

void tables_flat(uint8_t ve, int16_t lambda_x1000, int8_t spark) {
    std::memcpy(g_saved.ve, ve_table, sizeof(ve_table));
    std::memcpy(g_saved.lam, lambda_target_table_x1000, sizeof(lambda_target_table_x1000));
    std::memcpy(g_saved.spk, spark_table, sizeof(spark_table));
    for (uint8_t y = 0u; y < kTableAxisSize; ++y) {
        for (uint8_t x = 0u; x < kTableAxisSize; ++x) {
            ve_table[y][x] = ve;
            lambda_target_table_x1000[y][x] = lambda_x1000;
            spark_table[y][x] = spark;
        }
    }
}

void tables_restore() {
    std::memcpy(ve_table, g_saved.ve, sizeof(ve_table));
    std::memcpy(lambda_target_table_x1000, g_saved.lam, sizeof(lambda_target_table_x1000));
    std::memcpy(spark_table, g_saved.spk, sizeof(spark_table));
}

void reset_all() {
    ecu_sched_test_reset();
    engine_calc_reset();
    quick_crank_reset();
    transient_fuel_reset();
    fuel_reset_adaptives();
    map_estimator_init();
    timing_light_enable = 0u;
}

// Warm engine: CLT 90 C, IAT 25 C, 14 V, oil 3 bar, MAP-referenced regulator
// (rail = rated dP + MAP - baro, so the dP correction is exactly 1).
ems::drv::SensorData sensors_at(uint16_t map_kpa, uint16_t app_pct_x10) {
    ems::drv::SensorData s{};
    s.map_bar_x1000 = static_cast<uint16_t>(map_kpa * 10u);
    s.clt_degc_x10 = 900;
    s.iat_degc_x10 = 250;
    s.vbatt_mv = 14000u;
    s.oil_press_bar_x1000 = 3000u;
    s.fuel_press_bar_x1000 = static_cast<uint16_t>(
        fuel_press_nominal_bar_x1000 - (fuel_get_baro_bar_x100() - map_kpa) * 10);
    s.app_pct_x10 = app_pct_x10;
    s.tps_pct_x10 = app_pct_x10;
    return s;
}

EngineCalcIn input_at(uint32_t now_ms, uint32_t rpm, uint16_t map_kpa, uint16_t app_x10,
                      ems::drv::SyncState st = ems::drv::SyncState::FULL_SYNC) {
    EngineCalcIn in{};
    in.now_ms = now_ms;
    in.snap.rpm_x10 = rpm * 10u;
    in.snap.state = st;
    in.snap.tooth_period_ns = static_cast<uint32_t>(60e9 / (rpm * 60.0));
    in.snap.cmp_confirms = 2u;
    in.sensors = sensors_at(map_kpa, app_x10);
    return in;
}

// Runs `seconds` of 2 ms steps at a fixed point; returns the last output.
EngineCalcOut run(uint32_t& t, double seconds, uint32_t rpm, uint16_t map_kpa,
                  uint16_t app_x10,
                  ems::drv::SyncState st = ems::drv::SyncState::FULL_SYNC) {
    EngineCalcOut out{};
    const uint32_t n = static_cast<uint32_t>(seconds * 500.0);
    for (uint32_t i = 0u; i < n; ++i) {
        t += 2u;
        out = engine_calc_step(input_at(t, rpm, map_kpa, app_x10, st));
    }
    return out;
}

// Physics: injected mass per cylinder per cycle at the injector rating.
//   flow_us = REQ_FUEL x VE x (MAP / 101.325 kPa) x (T_ref / T_iat) / lambda
// times the coolant / IAT correction curves (calibration inputs). It is split
// over the 2 openings (semi-sequential, no cam on the host); each opening is
// lengthened so that opening x efficiency(opening) delivers its share (the
// injector small-pulse curve), then adds one dead time.
double eff(double t_us) {
    const uint16_t* ax = injector_scurve_pw_axis_us;
    const uint16_t* q = injector_scurve_corr_q8;
    if (t_us <= ax[0]) { return q[0] / 256.0; }
    for (int i = 1; i < 8; ++i) {
        if (t_us <= ax[i]) {
            const double f = (t_us - ax[i - 1]) / double(ax[i] - ax[i - 1]);
            return (q[i - 1] + f * (q[i] - q[i - 1])) / 256.0;
        }
    }
    return q[7] / 256.0;
}

double expected_pulse_us(double ve_pct, double map_kpa) {
    const double req = default_req_fuel_us();
    const double t_ref = 298.0, t_iat = 273.0 + 25.0;
    double flow = req * (ve_pct / 100.0) * (map_kpa / 101.325) * (t_ref / t_iat);
    flow *= corr_clt(900) / 256.0;
    flow *= corr_iat(250) / 256.0;
    const double dead = corr_vbatt(14000u);
    const double share = flow / 2.0;
    double open = share;
    for (int i = 0; i < 50; ++i) { open = share / eff(open); }  // exact fixed point
    return open + dead;
}

}  // namespace

void test_engine_calc_pw_matches_physics(void) {
    section("engine_calc: injector pulse at the scheduler = physics (idle / part / full load)");
    struct Pt { uint32_t rpm; uint16_t map_kpa; uint8_t ve; uint16_t app; };
    const Pt pts[] = {{900u, 35u, 45u, 0u}, {3000u, 60u, 75u, 250u}, {5500u, 100u, 95u, 900u}};
    for (const Pt& p : pts) {
        reset_all();
        tables_flat(p.ve, 1000, 15);
        uint32_t t = 1000u;
        const EngineCalcOut out = run(t, 3.0, p.rpm, p.map_kpa, p.app);
        const double got_us = out.inj_pw_ticks / 62.5;
        const double exp_us = expected_pulse_us(p.ve, p.map_kpa);
        const double err = 100.0 * (got_us - exp_us) / exp_us;
        std::printf("    %4u rpm MAP %3u kPa VE %2u: pulse %.0f us, physics %.0f us (%+.2f %%)\n",
                    p.rpm, p.map_kpa, p.ve, got_us, exp_us, err);
        CHECK_TRUE(out.committed, "committed to the scheduler");
        CHECK_TRUE(std::fabs(err) < 0.5, "pulse within 0.5 % of physics");
        tables_restore();
    }
}

void test_engine_calc_advance_and_timing_light(void) {
    section("engine_calc: advance from the table; timing light fixes it");
    reset_all();
    tables_flat(60, 1000, 22);
    uint32_t t = 1000u;
    EngineCalcOut out = run(t, 1.0, 3000u, 60u, 250u);
    // 22 deg table, IAT 25 C / CLT 90 C corrections are small (< 1 deg).
    CHECK_TRUE(out.spark_x10 >= 210 && out.spark_x10 <= 230,
               "running advance ~ table 22 deg (+ small corrections)");
    CHECK_EQ(ecu_sched_test_get_advance_x10(), static_cast<int32_t>(out.spark_x10),
             "scheduler holds the same 0.1 deg advance");
    timing_light_enable = 1u;
    timing_light_advance_x10 = 100;
    out = run(t, 0.1, 3000u, 60u, 250u);
    CHECK_EQ(out.spark_x10, 100, "timing light: 10.0 deg exactly, no corrections");
    timing_light_enable = 0u;
    tables_restore();
}

void test_engine_calc_cranking(void) {
    section("engine_calc: HALF sync cranking = REQ x crank mult(CLT), crank spark");
    reset_all();
    tables_flat(60, 1000, 22);
    uint32_t t = 1000u;
    const EngineCalcOut out = run(t, 0.2, 250u, 95u, 0u, ems::drv::SyncState::HALF_SYNC);
    CHECK_TRUE(out.committed, "committed while cranking");
    CHECK_EQ(out.spark_x10, static_cast<int16_t>(crank_spark_deg * 10), "crank spark");
    const QuickCrankOutput qc = quick_crank_update(t, 2500u, true, 900, 0);
    const double flow = default_req_fuel_us() * qc.fuel_mult_x256 / 256.0;
    const double exp_us = (flow + 2.0 * corr_vbatt(14000u)) / 2.0;
    const double got_us = out.inj_pw_ticks / 62.5;
    std::printf("    crank pulse %.0f us, expected %.0f us\n", got_us, exp_us);
    CHECK_TRUE(std::fabs(got_us - exp_us) / exp_us < 0.01, "crank pulse within 1 %");
    tables_restore();
}

void test_engine_calc_cuts(void) {
    section("engine_calc: DFCO by pedal, rev limit keeps spark");
    reset_all();
    tables_flat(60, 1000, 22);
    uint32_t t = 1000u;
    // Closed pedal at 3000 rpm, warm engine: fuel cut after the entry delay.
    EngineCalcOut out = run(t, 3.0, 3000u, 25u, 0u);
    CHECK_EQ(out.net_pw_us, 0u, "pedal closed at 3000 rpm -> DFCO, no fuel");
    // Pedal pressed: fuel back.
    out = run(t, 1.0, 3000u, 60u, 200u);
    CHECK_TRUE(out.net_pw_us > 0u, "pedal 20 % -> fuel back");

    reset_all();
    t = 1000u;
    out = run(t, 0.5, (rev_limit_rpm_x10 / 10u) + 200u, 90u, 900u);
    CHECK_TRUE(g_rev_limit_active, "above the rev limit -> limiter active");
    CHECK_EQ(out.pw_ms_x10, 0u, "fuel shown as cut");
    CHECK_TRUE(out.committed && out.spark_x10 > 0, "spark still committed");
    // Injetores inibidos: o filme de parede não pode acumular o PW que não saiu.
    CHECK_EQ(ems::engine::xtau_get_state().wall_fuel_us_q8, 0,
             "rev limit: filme do X-tau zerado durante o corte");
    // Pré-condição do teste: fora do corte, com o mesmo pedal, o filme acumula.
    reset_all();
    t = 1000u;
    out = run(t, 0.5, 3000u, 90u, 900u);
    CHECK_TRUE(ems::engine::xtau_get_state().wall_fuel_us_q8 > 0,
               "sem corte: o filme do X-tau acumula");
    // O laço entrega ao scheduler o pulso do modo atual e o do outro modo. No host o modo é
    // presync (2 aberturas): o pulso sequencial (1 abertura) tem de ser maior.
    {
        namespace si = ems::engine::sched_internal;
        CHECK_EQ(si::g_inj_pw_main_seq, 0u, "par de PW: principal calculado para presync");
        CHECK_TRUE(si::g_inj_pw_alt_ticks > si::g_inj_pw_ticks,
                   "par de PW: pulso sequencial maior que o de presync");
        CHECK_TRUE(si::g_inj_pw_alt_ticks < 2u * si::g_inj_pw_ticks,
                   "par de PW: menor que o dobro (o dead time não dobra)");
    }
    tables_restore();
}

void test_engine_calc_overrun_retard(void) {
    section("engine_calc: overrun spark retard on DFCO (pedal closed, 3000 rpm)");
    const uint8_t saved_ov = overrun_spark_retard_deg;
    tables_flat(60, 1000, 22);   // once per test: tables_restore() puts the originals back
    reset_all();
    overrun_spark_retard_deg = 0u;
    uint32_t t = 1000u;
    EngineCalcOut base = run(t, 3.0, 3000u, 25u, 0u);
    CHECK_EQ(base.net_pw_us, 0u, "pre-condition: DFCO active");

    reset_all();
    overrun_spark_retard_deg = 6u;
    t = 1000u;
    EngineCalcOut with = run(t, 3.0, 3000u, 25u, 0u);
    CHECK_EQ(with.net_pw_us, 0u, "pre-condition: DFCO active with retard on");
    CHECK_EQ(static_cast<int>(base.spark_x10) - static_cast<int>(with.spark_x10), 60,
             "committed spark is 6.0 deg later during overrun");
    // Pedal back: the retard follows the fuel ramp and then disappears.
    EngineCalcOut back = run(t, 2.0, 3000u, 60u, 200u);
    reset_all();
    overrun_spark_retard_deg = 0u;
    t = 1000u;
    EngineCalcOut ref = run(t, 3.0, 3000u, 60u, 200u);
    CHECK_TRUE(back.spark_x10 >= ref.spark_x10 - 2 && back.spark_x10 <= ref.spark_x10 + 2,
               "retard gone once the pedal is back and the ramp has finished");
    overrun_spark_retard_deg = saved_ov;
    tables_restore();
}

void test_engine_calc_antijerk_tip_in(void) {
    section("engine_calc: anti-jerk retarda o avanço no tip-in, em rampa, e volta a 0");
    const uint16_t sv_thr = antijerk_tpsdot_threshold_x10;
    const int16_t sv_ret = antijerk_retard_deg;
    const uint8_t sv_dec = antijerk_decay_x10ms;
    const uint8_t sv_dl = driveline_enable;
    tables_flat(60, 1000, 22);
    reset_all();
    antijerk_reset();
    antijerk_tpsdot_threshold_x10 = 30u;
    antijerk_retard_deg = 5;
    antijerk_decay_x10ms = 20u;   // 200 ms
    driveline_enable = 0u;

    uint32_t t = 1000u;
    EngineCalcOut steady = run(t, 1.0, 3000u, 60u, 100u);
    // Tip-in: pedal 10 % → 60 % em um passo de 2 ms (tpsdot saturado).
    t += 2u;
    EngineCalcOut first = engine_calc_step(input_at(t, 3000u, 60u, 600u));
    CHECK_TRUE(first.spark_x10 < steady.spark_x10 - 20,
               "tip-in: avanço cai pelo menos 2,0° no 1º passo");
    EngineCalcOut mid{};
    for (int i = 0; i < 50; ++i) { t += 2u; mid = engine_calc_step(input_at(t, 3000u, 60u, 600u)); }
    CHECK_TRUE(mid.spark_x10 > first.spark_x10 && mid.spark_x10 < steady.spark_x10,
               "~100 ms depois: retardo menor (rampa), ainda não zerado");
    EngineCalcOut done = run(t, 1.0, 3000u, 60u, 600u);
    CHECK_TRUE(done.spark_x10 >= steady.spark_x10 - 5,
               "janela vencida: avanço volta ao da tabela");

    antijerk_tpsdot_threshold_x10 = sv_thr;
    antijerk_retard_deg = sv_ret;
    antijerk_decay_x10ms = sv_dec;
    driveline_enable = sv_dl;
    antijerk_reset();
    tables_restore();
}

void test_engine_calc_tpsdot_source_on_etb_fault(void) {
    section("engine_calc: TPSdot (AE) segue a lâmina do ETB; com falha do TPS do ETB cai no pedal");
    const uint8_t sv_harness = etb_harness_present;
    etb_harness_present = 1u;
    tables_flat(60, 1000, 22);   // uma vez: tables_flat guarda as tabelas atuais para tables_restore
    auto tip_in = [&](bool etb_tps_fault) {
        reset_all();
        uint32_t t = 1000u;
        run(t, 1.0, 3000u, 60u, 100u);
        int16_t peak = 0;
        for (int i = 0; i < 25; ++i) {                    // 50 ms: pedal 10 % → 60 %
            t += 2u;
            const uint16_t app = static_cast<uint16_t>(100 + i * 20);
            EngineCalcIn in = input_at(t, 3000u, 60u, app);
            if (etb_tps_fault) {
                in.sensors.etb_tps_pct_x10 = 0u;          // o driver publica 0 com o TPS do ETB em falha
                in.sensors.throttle_fault_bits = ems::drv::THROTTLE_FAULT_ETB_TPS1;
            } else {
                in.sensors.etb_tps_pct_x10 = app;         // lâmina acompanha o pedal
            }
            engine_calc_step(in);
            if (map_get_tpsdot_x10() > peak) { peak = map_get_tpsdot_x10(); }
        }
        return peak;
    };
    CHECK_TRUE(tip_in(false) > 0, "ETB saudável: TPSdot positivo no tip-in (segue a lâmina)");
    CHECK_TRUE(tip_in(true) > 0, "TPS do ETB em falha: TPSdot ainda positivo (cai no pedal)");
    etb_harness_present = sv_harness;
    reset_all();
    tables_restore();
}

void test_engine_calc_dwell_floor(void) {
    section("engine_calc: dwell has a 0.5 ms floor even with a zeroed table");
    uint16_t saved[kIgnitionDwellTableSize];
    std::memcpy(saved, dwell_ms_x10_table, sizeof(saved));
    for (uint16_t& d : dwell_ms_x10_table) { d = 0u; }
    reset_all();
    tables_flat(60, 1000, 22);
    uint32_t t = 1000u;
    const EngineCalcOut out = run(t, 1.0, 3000u, 60u, 250u);
    CHECK_TRUE(out.committed, "committed");
    CHECK_TRUE(ecu_sched_test_get_dwell_ticks() >= 31250u, "dwell >= 0.5 ms (31250 ticks)");
    std::memcpy(dwell_ms_x10_table, saved, sizeof(saved));
    tables_restore();
}

void test_engine_calc_mspark_dwell_follows_normal(void) {
    section("engine_calc: multi-spark inter-dwell = % of normal dwell, floor 2.8 ms at 12 V");
    const uint16_t saved_pct = mspark_dwell_pct;
    constexpr uint32_t kTicksPerMs = 62500u;  // TIM5 at 62.5 MHz
    reset_all();
    tables_flat(60, 1000, 22);
    uint32_t t = 1000u;
    auto at_vbatt = [&](uint16_t vbatt_mv) {
        for (uint32_t i = 0u; i < 500u; ++i) {
            t += 2u;
            EngineCalcIn in = input_at(t, 1000u, 60u, 250u);
            in.sensors.vbatt_mv = vbatt_mv;
            engine_calc_step(in);
        }
    };
    // 12 V, 1000 rpm: normal dwell 3.0 ms x 1.23 = 3.7 ms.
    mspark_dwell_pct = 100u;
    at_vbatt(12000u);
    const uint32_t dwell = ecu_sched_test_get_dwell_ticks();
    CHECK_EQ(ecu_sched_test_get_mspark_inter_dwell_ticks(), dwell, "100 % equals the normal dwell");
    mspark_dwell_pct = 50u;
    at_vbatt(12000u);
    CHECK_EQ(ecu_sched_test_get_mspark_inter_dwell_ticks(), 28u * kTicksPerMs / 10u,
             "50 % of 3.7 ms is below the floor: 2.8 ms at 12 V");
    mspark_dwell_pct = 5u;
    at_vbatt(12000u);
    CHECK_EQ(ecu_sched_test_get_mspark_inter_dwell_ticks(), 28u * kTicksPerMs / 10u,
             "below the minimum % still holds the 2.8 ms floor");
    // 14 V: the dwell table row falls from 3.0 to 2.5 ms, the floor follows (2.8 x 25/30).
    at_vbatt(14000u);
    const uint32_t floor14 = ecu_sched_test_get_mspark_inter_dwell_ticks();
    CHECK_TRUE(floor14 >= 23u * kTicksPerMs / 10u && floor14 < 28u * kTicksPerMs / 10u,
               "floor scales down with battery voltage");
    mspark_dwell_pct = saved_pct;
    tables_restore();
}

void test_engine_calc_bench_lambda_closes_loop(void) {
    section("fuel_trim: bench lambda responds to the applied trim (no WBO2)");
    CHECK_EQ(fuel_bench_lambda_x1000(1000u, 0), 1050u, "no trim: engine reads 5 % lean");
    CHECK_EQ(fuel_bench_lambda_x1000(1000u, 50), 1000u, "trim +5 % brings lambda back to target");
    CHECK_EQ(fuel_bench_lambda_x1000(1000u, 100), 954u, "trim +10 % overshoots rich (1050/1.10)");
    CHECK_EQ(fuel_bench_lambda_x1000(900u, 0), 945u, "scales with the target");
    CHECK_EQ(fuel_bench_lambda_x1000(1000u, -2000), 3000u, "extreme negative trim clamps to 3.000");
    CHECK_EQ(fuel_bench_lambda_x1000(400u, 500), 400u, "never below the WBO2 floor (400 x 1.05 / 1.5 = 280)");
}

void test_engine_calc_limp_rpm_hysteresis(void) {
    section("engine_calc: limp rpm cut (3000 rpm) has 20 rpm hysteresis");
    reset_all();
    tables_flat(60, 1000, 22);
    uint32_t t = 1000u;
    auto step = [&](uint32_t rpm) {
        EngineCalcIn in = input_at(t += 2u, rpm, 60u, 250u);
        in.sensors.fault_bits = (1u << 3u);  // CLT fault -> limp_active
        const bool exposed = engine_calc_step(in).limp_rpm_cut;
        const bool reason = (g_fuel_cut_reasons & kFuelCutLimpRpm) != 0u;
        CHECK_EQ(exposed, reason, "limp_rpm_cut exposto = bit de corte de combustível");
        return reason;
    };
    for (int i = 0; i < 50; ++i) { step(2000u); }
    CHECK_FALSE(step(2990u), "below the limit: no cut");
    CHECK_TRUE(step(3010u), "above 3000 rpm: cut");
    CHECK_TRUE(step(2990u), "2990 rpm: still cut (inside hysteresis)");
    CHECK_FALSE(step(2970u), "2970 rpm: cut released");
    CHECK_FALSE(step(2990u), "2990 rpm: stays released");
    step(3010u);
    engine_calc_reset();
    CHECK_FALSE(step(2990u), "engine_calc_reset limpa o latch do corte");
    // PROTECT desliga o corte: o ETB também deixa de recebê-lo.
    limp_gating_set_protect_disable(kProtectDisLimpRpm);
    {
        EngineCalcIn in = input_at(t += 2u, 3010u, 60u, 250u);
        in.sensors.fault_bits = (1u << 3u);
        CHECK_FALSE(engine_calc_step(in).limp_rpm_cut, "PROTECT limp-rpm: limp_rpm_cut falso");
    }
    limp_gating_set_protect_disable(0u);
    tables_restore();
}

void test_engine_calc_map_fault_runs_on_model(void) {
    section("engine_calc: falha de MAP nao corta (partida e abaixo de 3000 rpm); corta acima");
    tables_flat(60, 1000, 22);   // uma vez: tables_restore() devolve os originais
    auto with_fault = [&](uint32_t rpm, ems::drv::SyncState st, uint32_t secs) {
        reset_all();
        uint32_t t = 1000u;
        EngineCalcOut out{};
        for (uint32_t i = 0; i < secs * 500u; ++i) {
            EngineCalcIn in = input_at(t += 2u, rpm, 60u, 250u, st);
            in.sensors.fault_bits = 0x01u;  // SensorId::MAP
            out = engine_calc_step(in);
        }
        return out;
    };
    EngineCalcOut c = with_fault(250u, ems::drv::SyncState::HALF_SYNC, 1u);
    CHECK_TRUE(c.committed && c.inj_pw_ticks > 0u, "partida com MAP em falha: injeta");
    EngineCalcOut r = with_fault(2000u, ems::drv::SyncState::FULL_SYNC, 2u);
    CHECK_TRUE(r.inj_pw_ticks > 0u && r.net_pw_us > 0u, "2000 rpm com MAP em falha: injeta (limp)");
    CHECK_TRUE(r.limp_active, "limp ativo");
    EngineCalcOut h = with_fault(4000u, ems::drv::SyncState::FULL_SYNC, 2u);
    CHECK_EQ(h.pw_ms_x10, 0u, "4000 rpm com MAP em falha: corte (limp acima de 3000 rpm)");
    tables_restore();
}

void test_engine_calc_vbatt_fault_safe_values(void) {
    section("engine_calc: Vbatt 0 / >18 V usa 12 V; queda <6 V prende em 6 V");
    tables_flat(60, 1000, 22);
    auto run_v = [&](uint16_t vbatt) {
        reset_all();
        uint32_t t = 1000u;
        EngineCalcOut out{};
        for (int i = 0; i < 1000; ++i) {
            EngineCalcIn in = input_at(t += 2u, 3000u, 60u, 250u);
            in.sensors.vbatt_mv = vbatt;
            out = engine_calc_step(in);
        }
        return out;
    };
    const EngineCalcOut nominal = run_v(12000u);
    const EngineCalcOut zero = run_v(0u);
    const EngineCalcOut high = run_v(25000u);
    CHECK_EQ(zero.dwell_ticks, nominal.dwell_ticks, "Vbatt 0: dwell de 12 V");
    CHECK_EQ(zero.inj_pw_ticks, nominal.inj_pw_ticks, "Vbatt 0: dead time de 12 V");
    const EngineCalcOut sag = run_v(3500u);
    const EngineCalcOut six = run_v(6000u);
    CHECK_EQ(sag.dwell_ticks, six.dwell_ticks, "Vbatt 3,5 V: dwell da linha de 6 V");
    CHECK_EQ(sag.inj_pw_ticks, six.inj_pw_ticks, "Vbatt 3,5 V: dead time da linha de 6 V");
    CHECK_TRUE(sag.inj_pw_ticks > nominal.inj_pw_ticks, "queda de Vbatt: dead time maior que o de 12 V");
    CHECK_EQ(high.dwell_ticks, nominal.dwell_ticks, "Vbatt 25 V: dwell de 12 V");
    CHECK_EQ(high.inj_pw_ticks, nominal.inj_pw_ticks, "Vbatt 25 V: dead time de 12 V");
    tables_restore();
}

void test_engine_calc_pw_drop_limit(void) {
    section("engine_calc: PW fall limiter bounds the pulse drop per 2 ms step");
    const uint16_t saved = fuel_pw_drop_max_us;
    auto worst_fall_us = [](uint16_t limit) {
        reset_all();
        tables_flat(60, 1000, 22);
        fuel_pw_drop_max_us = limit;
        uint32_t t = 1000u;
        run(t, 3.0, 3000u, 100u, 300u);                 // heavy load, steady
        double prev = engine_calc_step(input_at(t += 2u, 3000u, 100u, 300u)).inj_pw_ticks / 62.5;
        double worst = 0.0;
        for (int i = 0; i < 60; ++i) {                  // load removed, pedal kept open (no DFCO)
            const double cur =
                engine_calc_step(input_at(t += 2u, 3000u, 30u, 300u)).inj_pw_ticks / 62.5;
            if (prev - cur > worst) { worst = prev - cur; }
            prev = cur;
        }
        tables_restore();
        return worst;
    };
    const double free_fall = worst_fall_us(0u);
    const double limited = worst_fall_us(200u);
    std::printf("    worst fall per step: free %.0f us, limited(200) %.0f us\n", free_fall, limited);
    CHECK_TRUE(free_fall > 400.0, "pre-condition: without the limit the pulse falls fast");
    CHECK_TRUE(limited <= 200.0, "with the limit no step falls more than the limit");
    fuel_pw_drop_max_us = saved;
}

void test_engine_calc_driveline_retard(void) {
    section("engine_calc: driveline surge retard moves the committed spark");
    const uint8_t s_en = driveline_enable, s_deg = driveline_max_retard_deg;
    const uint16_t s_dd = driveline_dd_thresh_rpm_x10;
    tables_flat(60, 1000, 22);
    reset_all();
    driveline_enable = 0u;
    uint32_t t = 1000u;
    const EngineCalcOut base = run(t, 1.0, 3000u, 60u, 250u);

    reset_all();
    driveline_enable = 1u;
    driveline_max_retard_deg = 8u;
    driveline_dd_thresh_rpm_x10 = 50u;
    driveline_reset();
    t = 1000u;
    const EngineCalcOut steady = run(t, 1.0, 3000u, 60u, 250u);
    CHECK_EQ(steady.spark_x10, base.spark_x10, "steady rpm: no second difference, no retard");

    EngineCalcOut surge{};
    for (int i = 0; i < 400; ++i) {                     // rpm oscillating +-10 rpm every step
        const uint32_t rpm = (i & 1) ? 3010u : 3000u;
        surge = engine_calc_step(input_at(t += 2u, rpm, 60u, 250u));
    }
    CHECK_EQ(static_cast<int>(base.spark_x10) - static_cast<int>(surge.spark_x10), 80,
             "surging rpm: spark 8.0 deg later (the configured maximum)");

    driveline_enable = 0u;
    reset_all();
    t = 1000u;
    EngineCalcOut off = run(t, 1.0, 3000u, 60u, 250u);
    for (int i = 0; i < 400; ++i) {
        const uint32_t rpm = (i & 1) ? 3010u : 3000u;
        off = engine_calc_step(input_at(t += 2u, rpm, 60u, 250u));
    }
    CHECK_EQ(off.spark_x10, base.spark_x10, "driveline disabled: surging rpm leaves the spark alone");
    driveline_enable = s_en; driveline_max_retard_deg = s_deg; driveline_dd_thresh_rpm_x10 = s_dd;
    driveline_reset();
    tables_restore();
}

// O spark-skip recalcula a máscara só na borda de subida do `phase_A` entre voltas (fase do came),
// e a perde ao sair de FULL_SYNC — exercitado através do engine_calc_step, não chamando o módulo
// com `cycle_start` à mão.
void test_engine_calc_spark_skip_follows_cam_phase(void) {
    section("engine_calc: spark-skip segue a fase do came (borda de subida) e zera sem sync");
    reset_all();
    spark_skip_reset();
    const uint16_t sv_w = spark_skip_window_rpm_x10;
    const uint8_t  sv_m = spark_skip_max_q8;
    const uint32_t sv_hard = rev_limit_rpm_x10;
    rev_limit_rpm_x10 = 70000u;           // limitador em 7000 rpm
    spark_skip_window_rpm_x10 = 1000u;    // janela de 100 rpm abaixo do limitador
    spark_skip_max_q8 = 128u;
    uint32_t t = 1000u;
    const uint32_t rpm = 6950u;           // dentro da janela (limitador em 7000)

    auto step = [&](uint16_t tooth, bool phase_a,
                    ems::drv::SyncState st = ems::drv::SyncState::FULL_SYNC) {
        EngineCalcIn in = input_at(t += 2u, rpm, 60u, 250u, st);
        in.snap.tooth_index = tooth;
        in.snap.phase_A = phase_a;
        engine_calc_step(in);
    };
    auto rev = [&](bool phase_a) { step(57u, phase_a); step(0u, phase_a); };   // wrap do tooth_index

    for (int i = 0; i < 5; ++i) { step(static_cast<uint16_t>(10 + i), false); }
    CHECK_EQ(spark_skip_mask(), 0u, "sem wrap de dente: máscara vazia");

    rev(true);                             // borda de subida: abre o ciclo de 720°
    const uint8_t m1 = spark_skip_mask();
    CHECK_TRUE(m1 != 0u, "borda de subida do phase_A calcula a máscara");

    rev(false);                            // 2ª volta do ciclo: mantém
    CHECK_EQ(spark_skip_mask(), m1, "phase_A em false: máscara mantida");

    rev(true);                             // novo ciclo: recalcula e rotaciona
    CHECK_TRUE(spark_skip_mask() != m1, "novo ciclo: máscara rotaciona para outro cilindro");

    rev(true);                             // phase_A congelado em true: não recalcula a cada volta
    const uint8_t m3 = spark_skip_mask();
    rev(true);
    CHECK_EQ(spark_skip_mask(), m3, "phase_A congelado em true não recalcula a cada volta");

    step(10u, true, ems::drv::SyncState::HALF_SYNC);
    CHECK_EQ(spark_skip_mask(), 0u, "fora de FULL_SYNC: máscara zerada");

    spark_skip_window_rpm_x10 = sv_w;
    spark_skip_max_q8 = sv_m;
    rev_limit_rpm_x10 = sv_hard;
    spark_skip_reset();
}

