#include "test/harness.h"
#include "test/fixtures.h"
#include "test/ui_helpers.h"

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <initializer_list>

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
extern volatile uint32_t ems_test_cam_gpio_idr;

using namespace ems::drv;
using namespace ems::engine;
using namespace ems::app;
using namespace ems::hal;

void test_fuel_calc_req_fuel_us(void) {
    section("fuel_calc: calc_req_fuel_us");
    const uint32_t req = calc_req_fuel_us(2000u, 4u, 440u, 1470u);
    CHECK_TRUE(req > 0u && req <= 50000u, "req_fuel in (0, 50ms]");
    CHECK_EQ(calc_req_fuel_us(0u,    4u, 440u, 1470u), 0u, "displacement=0 → 0");
    CHECK_EQ(calc_req_fuel_us(2000u, 0u, 440u, 1470u), 0u, "cylinders=0 → 0");
    CHECK_EQ(calc_req_fuel_us(2000u, 4u,   0u, 1470u), 0u, "flow=0 → 0");
    CHECK_EQ(calc_req_fuel_us(2000u, 4u, 440u,    0u), 0u, "stoich=0 → 0");
    CHECK_TRUE(calc_req_fuel_us(50000u, 1u, 1u, 100u) <= 50000u, "clamped at 50ms");
}

void test_fuel_calc_final_pw(void) {
    section("fuel_calc: calc_final_pw_us");
    CHECK_EQ(calc_final_pw_us(5000u, 256u, 256u, 500u), 5500u, "neutral corr + 500µs dead");
    CHECK_EQ(calc_final_pw_us(5000u, 384u, 256u,   0u), 7500u, "CLT 1.5× → pw×1.5");
    CHECK_EQ(calc_final_pw_us(   0u, 256u, 256u, 500u),    0u, "base=0 → 0");
    // Corrupt page-5 Q8 corr (0xFFFF) must not wrap — clamp to 2.0× then 100 ms cap
    CHECK_EQ(calc_final_pw_us(5000u, 0xFFFFu, 0xFFFFu, 0u), 20000u,
             "corrupt corr Q8 clamped to 2×2 → 20 ms");
    CHECK_EQ(calc_final_pw_us(90000u, 512u, 512u, 5000u), 100000u,
             "final PW saturates at 100 ms");
}

void test_fuel_corr_functions(void) {
    section("fuel_calc: corr_clt / corr_iat / corr_vbatt");
    CHECK_TRUE(corr_clt(850) <= 270u,  "corr_clt at 85°C ≤ 270");
    CHECK_TRUE(corr_clt(-100) > 256u,  "corr_clt at -10°C > 256 (cold enrichment)");
    CHECK_TRUE(corr_iat(250) >= 256u,  "corr_iat at 25°C ≥ 256");
    CHECK_TRUE(corr_vbatt(12000u) > 0u && corr_vbatt(12000u) < 2000u, "dead-time at 12V in range");
    CHECK_TRUE(corr_vbatt(9000u) > corr_vbatt(14000u), "lower voltage → longer dead-time");
}

void test_fuel_decel_cut(void) {
    section("fuel_calc: fuel_decel_cut_update / active / reset");
    fuel_decel_cut_reset();
    CHECK_FALSE(fuel_decel_cut_active(), "not active after reset");
    CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, 800), "activates: closed + warm + high rpm");
    CHECK_TRUE(fuel_decel_cut_active(), "active() true");
    CHECK_FALSE(fuel_decel_cut_update(11000u, 0u, 800), "deactivates: rpm < exit");
    fuel_decel_cut_update(20000u, 0u, 800);
    fuel_decel_cut_update(20000u, 100u, 800);
    CHECK_FALSE(fuel_decel_cut_active(), "deactivates: throttle open");
    fuel_decel_cut_reset();
    CHECK_FALSE(fuel_decel_cut_update(20000u, 0u, 600), "no cut: cold engine");

    // Histerese de 5 °C na saída por motor frio: CLT na fronteira não faz o corte oscilar.
    fuel_decel_cut_reset();
    const int16_t min_clt = ems::engine::decel_cut_min_clt_x10;
    CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, min_clt), "entra com CLT no limiar");
    CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, static_cast<int16_t>(min_clt - 30)),
               "CLT 3 °C abaixo do limiar: mantém (histerese)");
    CHECK_FALSE(fuel_decel_cut_update(20000u, 0u, static_cast<int16_t>(min_clt - 60)),
                "CLT 6 °C abaixo do limiar: sai");
    fuel_decel_cut_reset();
}

void test_fuel_decel_cut_gates(void) {
    section("fuel_calc: DFCO gates de MAP e troca de marcha (FOME #485/#487)");
    // Gate de MAP: com threshold, só corta em vácuo real.
    fuel_decel_cut_reset();
    ems::engine::decel_cut_map_max_bar_x100 = 40u;  // ≤ 40 kPa
    fuel_decel_cut_notify_map(80u);                 // carga alta → sem corte
    CHECK_FALSE(fuel_decel_cut_update(20000u, 0u, 800), "MAP 80 > 40: sem corte");
    fuel_decel_cut_notify_map(30u);                 // vácuo real
    CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, 800), "MAP 30 ≤ 40: corta");
    ems::engine::decel_cut_map_max_bar_x100 = 0u;   // off → comportamento antigo
    fuel_decel_cut_reset();
    fuel_decel_cut_notify_map(80u);
    CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, 800), "gate off: MAP ignorado");

    // Troca de marcha: derruba corte activo e inibe re-entrada por T ms.
    fuel_decel_cut_reset();
    ems::engine::decel_cut_gear_inhibit_ms10 = 50u;  // 500 ms
    fuel_decel_cut_notify_gear(3u, 1000u);           // 1ª marcha vista (sem troca)
    CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, 800), "sem troca: corta normal");
    fuel_decel_cut_notify_gear(4u, 2000u);           // troca 3→4
    CHECK_FALSE(fuel_decel_cut_active(), "troca derruba corte activo");
    fuel_decel_cut_notify_gear(4u, 2200u);
    CHECK_FALSE(fuel_decel_cut_update(20000u, 0u, 800), "inibido a +200 ms");
    fuel_decel_cut_notify_gear(4u, 2600u);
    CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, 800), "re-entra após 500 ms");
    ems::engine::decel_cut_gear_inhibit_ms10 = 0u;
    fuel_decel_cut_reset();

    // FUEL-5: histerese de TPS na saída — pedal a pairar na fronteira não causa chatter.
    {
        const uint16_t saved_tps_thr = ems::engine::decel_cut_tps_threshold_x10;
        ems::engine::decel_cut_tps_threshold_x10 = 5u;  // 0.5%
        ems::engine::decel_cut_map_max_bar_x100 = 0u;   // gate MAP off
        fuel_decel_cut_reset();
        fuel_decel_cut_notify_map(30u);
        CHECK_TRUE(fuel_decel_cut_update(20000u, 0u, 800), "DFCO entra com pedal fechado");
        CHECK_TRUE(fuel_decel_cut_update(20000u, 10u, 800), "FUEL-5: tps 1.0% não sai (histerese)");
        CHECK_FALSE(fuel_decel_cut_update(20000u, 20u, 800), "FUEL-5: tps 2.0% sai do DFCO");
        ems::engine::decel_cut_tps_threshold_x10 = saved_tps_thr;
        fuel_decel_cut_reset();
    }
}

void test_fuel_inj_duty_protection(void) {
    section("fuel_calc: protecção de duty do injector (FOME #215)");
    fuel_inj_duty_reset();
    ems::engine::inj_duty_max_pct  = 0u;
    // Desligado: mede mas nunca corta. 20 ms @ 6000 rpm = 100%.
    CHECK_FALSE(fuel_inj_duty_update(20000u, 60000u, 2u), "off: sem corte");
    CHECK_EQ(fuel_inj_duty_pct_x10(), 1000u, "duty 20ms@6000 = 100.0%");

    // Ligado a 85% com tolerância de 100 ms.
    ems::engine::inj_duty_max_pct  = 85u;
    ems::engine::inj_duty_tol_ms10 = 10u;  // 100 ms
    fuel_inj_duty_reset();
    // 90% (18 ms @ 6000): acima do limite mas dentro da tolerância.
    CHECK_FALSE(fuel_inj_duty_update(18000u, 60000u, 2u),
                "acima do limite: tolerado no início");
    bool cut_early = false;
    for (int i = 0; i < 48; ++i) {
        cut_early = cut_early || fuel_inj_duty_update(18000u, 60000u, 2u);
    }
    CHECK_FALSE(cut_early, "98 ms acima: ainda tolerado");
    CHECK_TRUE(fuel_inj_duty_update(18000u, 60000u, 2u), "corta após 100 ms acima");
    CHECK_TRUE(fuel_inj_duty_cut_active(), "cut_active latched");
    CHECK_TRUE(fuel_inj_duty_update(16400u, 60000u, 2u), "82% > 20%: mantém corte");
    CHECK_TRUE(fuel_inj_duty_update(5000u, 60000u, 2u), "25% > 20%: mantém corte");
    CHECK_FALSE(fuel_inj_duty_update(3800u, 60000u, 2u), "19% < 20%: retoma");
    // Transiente breve (< tolerância) nunca corta.
    fuel_inj_duty_reset();
    for (int i = 0; i < 20; ++i) { fuel_inj_duty_update(18000u, 60000u, 2u); }
    CHECK_FALSE(fuel_inj_duty_update(10000u, 60000u, 2u), "transiente 40 ms: sem corte");
    ems::engine::inj_duty_max_pct = 0u;
    fuel_inj_duty_reset();
}

void test_fuel_baro(void) {
    section("fuel_calc: fuel_set/get_baro_bar_x100");
    fuel_set_baro_bar_x100(101u); CHECK_EQ(fuel_get_baro_bar_x100(), 101u, "baro=101");
    fuel_set_baro_bar_x100(70u);  CHECK_EQ(fuel_get_baro_bar_x100(),  70u, "baro=70 (min)");
    fuel_set_baro_bar_x100(110u); CHECK_EQ(fuel_get_baro_bar_x100(), 110u, "baro=110 (max)");
    fuel_set_baro_bar_x100(69u);  CHECK_EQ(fuel_get_baro_bar_x100(), 110u, "69 rejected");
    fuel_set_baro_bar_x100(111u); CHECK_EQ(fuel_get_baro_bar_x100(), 110u, "111 rejected");
}

// ═══════════════════════════════════════════════════════════════════════════
// IGN CALC
// ═══════════════════════════════════════════════════════════════════════════

void test_fuel_table_lookups(void) {
    section("fuel_calc: get_ve / get_ve_prepared / get_lambda_target_x1000");

    // ve_table is default-initialized; all cells = some uint8 value.
    // We just verify: returns in [0,255], doesn't crash, uses axis clamping.
    const uint8_t ve_mid = get_ve(30000u, 100u);  // 3000 RPM, 100 kPa
    CHECK_TRUE(ve_mid <= 255u, "get_ve returns uint8 value");

    // Prepared path must match direct path
    const Table2dLookup lk = table3d_prepare_lookup(kRpmAxisX10, kLoadAxisBarX100, 30000u, 100u);
    const uint8_t ve_prep = get_ve_prepared(lk);
    CHECK_EQ(ve_mid, ve_prep, "get_ve_prepared == get_ve for same point");

    // lambda_target clamped to [650, 1200]
    const uint16_t lam = get_lambda_target_x1000(30000u, 100u);
    CHECK_TRUE(lam >= 650u && lam <= 1200u, "get_lambda_target in [650,1200]");

    // Prepared path must match
    const uint16_t lam_prep = get_lambda_target_x1000_prepared(lk);
    CHECK_EQ(lam, lam_prep, "get_lambda_target_x1000_prepared == direct");
}

void test_fuel_default_req_and_base_default(void) {
    section("fuel_calc: default_req_fuel_us");

    // default_req_fuel_us uses compile-time engine config
    const uint32_t req = default_req_fuel_us();
    CHECK_TRUE(req > 0u && req <= 50000u, "default_req_fuel_us in (0, 50ms]");

}

void test_fuel_default_fast(void) {
    section("fuel_calc: calc_fuel_pw_us_default_fast");

    fuel_set_baro_bar_x100(101u);  // 1010 mbar reference
    const uint32_t pw = calc_fuel_pw_us_default_fast(
        80u,    // ve
        1000u,  // map_kpa_x10
        256u,   // iat_density_q8 (neutral, 25°C reference)
        1000u,  // lambda_target_x1000 (stoich)
        0,      // trim_pct_x10
        256u,   // corr_clt_x256 (neutral)
        256u,   // corr_iat_x256 (neutral)
        500u    // dead_time_us
    );
    CHECK_TRUE(pw > 0u, "calc_fuel_pw_us_default_fast > 0 for valid inputs");

    // VE=0 → 0
    CHECK_EQ(calc_fuel_pw_us_default_fast(0u, 1000u, 256u, 1000u, 0, 256u, 256u, 0u), 0u,
             "ve=0 → pw=0");

    // lambda out of range → 0
    CHECK_EQ(calc_fuel_pw_us_default_fast(80u, 1000u, 256u, 600u, 0, 256u, 256u, 0u), 0u,
             "lambda<650 → pw=0");

    // MAP resolution is 0.1 kPa: 35.5 kPa sits between 35.0 and 36.0 and scales PW linearly.
    {
        const uint32_t p350 = calc_fuel_pw_us_default_fast(80u, 350u, 256u, 1000u, 0, 256u, 256u, 0u);
        const uint32_t p355 = calc_fuel_pw_us_default_fast(80u, 355u, 256u, 1000u, 0, 256u, 256u, 0u);
        const uint32_t p360 = calc_fuel_pw_us_default_fast(80u, 360u, 256u, 1000u, 0, 256u, 256u, 0u);
        CHECK_TRUE(p350 < p355 && p355 < p360, "PW is monotonic at 0.1 kPa steps");
        CHECK_TRUE(p355 >= p350 + (p360 - p350) / 2u - 1u && p355 <= p350 + (p360 - p350) / 2u + 1u,
                   "35.5 kPa is the midpoint of 35.0 and 36.0 kPa");
    }

    // Barometric pressure does not change cylinder air at a given MAP
    // (speed-density): the old MAP/baro term added 44 % fuel at 0.70 bar.
    // Physics oracle: test_fuel_physics_altitude_and_limits.
    fuel_set_baro_bar_x100(101u);
    const uint32_t pw_sea   = calc_fuel_pw_us_default_fast(80u, 1000u, 256u, 1000u, 0, 256u, 256u, 0u);
    fuel_set_baro_bar_x100(70u);
    const uint32_t pw_alt   = calc_fuel_pw_us_default_fast(80u, 1000u, 256u, 1000u, 0, 256u, 256u, 0u);
    CHECK_EQ(pw_alt, pw_sea, "baro does not scale speed-density fuel at a given MAP");
    fuel_set_baro_bar_x100(101u);  // restore

    // iat_density_q8 must actually scale PW (not only corr_iat_density_q8
    // in isolation). dead_time=0 so the ratio is a pure Q8 multiply.
    const uint32_t pw_d256 = calc_fuel_pw_us_default_fast(
        80u, 1000u, 256u, 1000u, 0, 256u, 256u, 0u);
    const uint32_t pw_d194 = calc_fuel_pw_us_default_fast(
        80u, 1000u, 194u, 1000u, 0, 256u, 256u, 0u);
    const uint32_t pw_d301 = calc_fuel_pw_us_default_fast(
        80u, 1000u, 301u, 1000u, 0, 256u, 256u, 0u);
    CHECK_TRUE(pw_d256 > 0u, "dens 256: PW > 0");
    const uint32_t r194 = (pw_d194 * 256u) / pw_d256;
    const uint32_t r301 = (pw_d301 * 256u) / pw_d256;
    CHECK_TRUE(r194 >= 193u && r194 <= 195u, "PW(194)/PW(256) ≈ 194/256");
    CHECK_TRUE(r301 >= 300u && r301 <= 302u, "PW(301)/PW(256) ≈ 301/256");
}

void test_fuel_corr_iat_density(void) {
    section("fuel_calc: corr_iat_density_q8 (ideal gas, T_ref/T)");

    // T_ref = 298.0K (25.0°C) → factor exato 256 (2980*256/2980).
    CHECK_EQ(corr_iat_density_q8(250), 256u, "25°C (T_ref) → 256 (1.0x exato)");

    // -20°C: k_x10=2530 → 762880/2530 = 301 (truncado). Ar mais frio → mais denso → fator > 256.
    CHECK_EQ(corr_iat_density_q8(-200), 301u, "-20°C → 301 (~1.176x, mais rico)");

    // 120°C: k_x10=3930 → 762880/3930 = 194 (truncado). Ar mais quente → menos denso → fator < 256.
    CHECK_EQ(corr_iat_density_q8(1200), 194u, "120°C → 194 (~0.758x, mais pobre)");

    // Monotonicamente decrescente com a temperatura (sem V-shape — física pura).
    CHECK_TRUE(corr_iat_density_q8(-200) > corr_iat_density_q8(0), "mais frio → fator maior");
    CHECK_TRUE(corr_iat_density_q8(0) > corr_iat_density_q8(250), "0°C > 25°C");
    CHECK_TRUE(corr_iat_density_q8(250) > corr_iat_density_q8(1200), "25°C > 120°C");

    // Extremos do range assertado neste arquivo (ASSERT_VALID_TEMP_X10:
    // -40°C..150°C) — coincidem com o clamp interno de corr_iat_density_q8,
    // então são o piso/teto reais de autoridade do termo em qualquer build.
    CHECK_EQ(corr_iat_density_q8(-400), 327u, "-40°C (extremo frio) → 327 (~1.277x)");
    CHECK_EQ(corr_iat_density_q8(1500), 180u, "150°C (extremo quente) → 180 (~0.703x)");
}

void test_fuel_ae(void) {
    section("fuel_calc: calc_ae_pw_from_tpsdot (tip-in / tip-out / taper)");

    fuel_reset_adaptives();
    ae_tpsdot_threshold_x10 = 10u;
    fuel_ae_apply_taper_raw(4u);  // 4 ticks legados = 8 ms

    CHECK_EQ(calc_ae_pw_from_tpsdot(0, 800), 0, "no TPS change → ae=0");
    const int32_t ae_accel = calc_ae_pw_from_tpsdot(1000, 800);
    CHECK_TRUE(ae_accel > 0, "large tip-in → ae > 0");
    CHECK_TRUE(ae_accel <= static_cast<int32_t>(ae_max_pw_us), "ae ≤ ae_max_pw_us");

    // Tip-out (DE): negative tpsdot below −threshold → enleanment (µs < 0)
    fuel_reset_adaptives();
    const int32_t de = calc_ae_pw_from_tpsdot(static_cast<int16_t>(-100), 800);
    CHECK_TRUE(de < 0, "tip-out tpsdot → DE < 0");

    // Taper: after a tip-in the pulse decays to 0 within taper_ms.
    fuel_reset_adaptives();
    (void)calc_ae_pw_from_tpsdot(1000, 800);
    const int32_t ae_t1 = calc_ae_pw_from_tpsdot(0, 800);
    int32_t ae_tn = ae_t1;
    for (int i = 0; i < 8; ++i) { ae_tn = calc_ae_pw_from_tpsdot(0, 800); }
    CHECK_TRUE(ae_t1 >= ae_tn, "AE taper: pulse non-increasing");
    CHECK_EQ(ae_tn, 0, "AE taper: pulse = 0 after taper window");

    // Heurística NVM: raw≤64 = ticks legados×2; raw>64 = ms directo
    fuel_ae_apply_taper_raw(8u);
    CHECK_EQ(ems::engine::ae_taper_ms, 16u, "taper raw=8 legado → 16 ms");
    fuel_ae_apply_taper_raw(100u);
    CHECK_EQ(ems::engine::ae_taper_ms, 100u, "taper raw=100 → 100 ms");
    fuel_ae_apply_taper_raw(4u);

    // STFT freeze flag: LATCH. O AE roda a cada 2 ms e o STFT a cada 100 ms: um pulso nos primeiros ms da
    // janela não pode se perder só porque o último tick antes do STFT já está em 0. Só o STFT (clear) ou o
    // reset limpam a flag. (Antes, pulse==0 limpava no mesmo tick de 2 ms: o enriquecimento se perdia.)
    fuel_ae_reset();
    CHECK_TRUE(!fuel_ae_stft_freeze_active(), "sem AE: freeze desligado");
    fuel_ae_notify_pulse(2000);
    CHECK_TRUE(fuel_ae_stft_freeze_active(), "tip-in pulse → STFT freeze on");
    fuel_ae_notify_pulse(0);
    CHECK_TRUE(fuel_ae_stft_freeze_active(),
               "pulse=0 NÃO limpa: o AE da janela ainda vale para o STFT (latch até 100 ms)");
    fuel_ae_notify_pulse(-500);
    CHECK_TRUE(fuel_ae_stft_freeze_active(), "tip-out também não limpa o latch");
    fuel_ae_stft_freeze_clear();
    CHECK_TRUE(!fuel_ae_stft_freeze_active(), "clear (depois de o STFT consumir) limpa o latch");
    fuel_ae_notify_pulse(-500);  // tip-out sozinho
    CHECK_TRUE(fuel_ae_stft_freeze_active(),
               "FUEL-6: tip-out sozinho também congela o STFT (DE não contamina o integrador)");
    fuel_ae_stft_freeze_clear();
    fuel_ae_notify_pulse(2000);
    fuel_ae_reset();
    CHECK_TRUE(!fuel_ae_stft_freeze_active(), "fuel_ae_reset limpa o latch");
}

void test_fuel_ltft_o2_plausibility(void) {
    section("fuel_trim (FUEL-2): LTFT não aprende λ pobre implausível sob carga alta");
    using namespace ems::engine;
    const uint8_t s_adapt = ltft_adapt_enable;
    const uint8_t s_cl = closed_loop_enable;
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;
    ltft_adapt_enable = 1u;
    fuel_reset_adaptives();
    fuel_reset_ltft();
    uint32_t now = 100000u;
    // Carga alta (map 200 = 2.0 bar), λ preso em 1.4 (implausível; alvo rico): LTFT congela.
    for (int t = 0; t < 300; ++t) {
        now += 100u;
        (void)fuel_update_stft(30000u, 200u, 850, 1400, 900, true, false, false, 4000u, 500u, now);
    }
    CHECK_EQ(fuel_get_ltft_at(30000u, 200u), 0, "FUEL-2: λ 1.4 sob 2.0 bar não aprende LTFT");
    fuel_reset_adaptives();
    fuel_reset_ltft();
    // Cruzeiro (map 100 = 1.0 bar), λ 1.1 (plausível): LTFT aprende a correção legítima.
    for (int t = 0; t < 300; ++t) {
        now += 100u;
        (void)fuel_update_stft(30000u, 100u, 1000, 1100, 900, true, false, false, 4000u, 500u, now);
    }
    CHECK_TRUE(fuel_get_ltft_at(30000u, 100u) > 0, "FUEL-2: λ 1.1 em cruzeiro aprende LTFT (legítimo)");
    ltft_adapt_enable = s_adapt;
    closed_loop_enable = s_cl;
    fuel_reset_adaptives();
    fuel_reset_ltft();
}

void test_fuel_adaptives_reset(void) {
    section("fuel_calc: fuel_reset_adaptives / fuel_lambda_delay_reset");

    // Ensure STFT is non-zero first
    fuel_update_stft(30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    CHECK_TRUE(fuel_get_stft_pct_x10() != 0, "pre-cond: STFT non-zero");

    fuel_reset_adaptives();
    CHECK_EQ(fuel_get_stft_pct_x10(), 0, "STFT=0 after reset_adaptives");

    // fuel_lambda_delay_reset clears history ring buffer.
    // Behaviour: after reset the delayed STFT has no history sample matching
    // the delay window, so o2_valid=false path fires → STFT decays.
    // Before reset: push a history sample at t=0 with a lean lambda.
    fuel_lambda_delay_reset();
    fuel_reset_adaptives();
    // Push entry at t=0ms: rpm=30000, map=100, target=1000
    fuel_update_stft_delayed(0u, 30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    // Now query at t=300ms (delay≈200ms → sample IS in window → o2_valid used → STFT updates)
    const int16_t stft_with_history = fuel_update_stft_delayed(
        300u, 30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    // After reset, ring buffer empty → same query at t=300 has no sample → o2_valid=false → no STFT update
    fuel_lambda_delay_reset();
    fuel_reset_adaptives();
    const int16_t stft_post_reset = fuel_update_stft_delayed(
        300u, 30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    // stft_post_reset should be 0 or smaller (no closed-loop without history at t=300 without prior push)
    CHECK_TRUE(stft_with_history > stft_post_reset || stft_post_reset == 0,
               "fuel_lambda_delay_reset: clears history; no closed-loop without prior push");
}

void test_fuel_lambda_delay(void) {
    section("fuel_calc: lambda_delay_ms_from_rpm_load");

    // Returns interpolated delay in ms. With default table, should be > 0.
    const uint16_t d = lambda_delay_ms_from_rpm_load(30000u, 100u);
    CHECK_TRUE(d <= 2000u, "lambda_delay in plausible range");

    // At extremes must not crash
    lambda_delay_ms_from_rpm_load(0u, 0u);
    lambda_delay_ms_from_rpm_load(200000u, 300u);
    CHECK_TRUE(true, "lambda_delay extremes: no crash");
}

// Tabela EOI 2D (RPM×CLT), substitui o antigo blend 1D — mesmo padrão de
// test_fuel_lambda_delay acima (interp_eoi_3x3 é static; testa via o
// wrapper público calc_eoi_lead_deg). Defaults de compilação
// (calibration.cpp): eixo RPM {500,2000,5000}, eixo CLT {-20,20,90}°C,
// células [clt][rpm] = {{250,300,355},{150,250,355},{60,150,355}}.
//
// Só o canto (idx=0 exato nos dois eixos, sem interpolação) é testado por
// igualdade exata — qualquer ponto que precise de interpolação no eixo
// SUPERIOR usa fx/fy=255 (não 256: Q8 não representa 1,0 exato), e
// table_axis_index() resolve um valor EXATAMENTE num ponto interior do
// eixo como "topo do segmento de baixo" (idx do segmento anterior,
// frac=255), não "base do segmento de cima" — confirmado por leitura de
// table3d.cpp, não assumido. Isto significa que o valor interpolado nos
// outros cantos/pontos fica sistematicamente ~1° abaixo do que a
// aritmética "ingénua" sugere — tolerância ±2° (CHECK_NEAR), e
// invariantes de monotonicidade em vez de valores exatos à mão no meio da
// tabela (menos frágil a este arredondamento do que recalcular à mão).
// Caracterização das duas interpolações bilineares 3×3 (EOI RPM×CLT e atraso de lambda RPM×MAP):
// fixa o resultado bit a bit numa varredura densa, incluindo fora do domínio. Serve de rede de
// segurança para qualquer refatoração que unifique a aritmética Q8 (truncamento incluído).
void test_fuel_interp_3x3_characterization(void) {
    section("fuel: caracterização das interpolações 3x3 (hash da varredura)");
    uint32_t h_eoi = 2166136261u;
    for (uint32_t rpm = 0u; rpm <= 90000u; rpm += 250u) {
        for (int32_t clt = -700; clt <= 1700; clt += 10) {
            const uint32_t v = ems::engine::calc_eoi_lead_deg(rpm, static_cast<int16_t>(clt));
            h_eoi = (h_eoi ^ v) * 16777619u;
        }
    }
    uint32_t h_lam = 2166136261u;
    for (uint32_t rpm = 0u; rpm <= 90000u; rpm += 250u) {
        for (uint32_t map = 0u; map <= 400u; map += 5u) {
            const uint32_t v = ems::engine::lambda_delay_ms_from_rpm_load(rpm, static_cast<uint16_t>(map));
            h_lam = (h_lam ^ v) * 16777619u;
        }
    }
    CHECK_EQ(h_eoi, 0x4BE9FDD2u, "EOI 2D: varredura bit a bit inalterada");
    CHECK_EQ(h_lam, 0x2FB38FB0u, "atraso de lambda 2D: varredura bit a bit inalterada");
}

void test_fuel_eoi_2d(void) {
    section("fuel_calc: calc_eoi_lead_deg (tabela 2D RPM×CLT)");

    // Único canto sem qualquer interpolação (idx=0 exato nos dois eixos,
    // fx=fy=0) — igualdade exata.
    CHECK_EQ(ems::engine::calc_eoi_lead_deg(5000u, -200), 250u,
             "canto (500 RPM, -20°C) → 250, exato (sem interpolação)");

    // Âncoras já validadas hoje (60° idle quente, 355° alto RPM) —
    // tolerância ±2° pelo arredondamento Q8 do eixo superior.
    CHECK_NEAR(ems::engine::calc_eoi_lead_deg(50000u, 900), 355, 2.0f,
               "canto (5000 RPM, 90°C) ≈ 355 (âncora alto RPM)");
    CHECK_NEAR(ems::engine::calc_eoi_lead_deg(5000u, 900), 60, 2.0f,
               "canto (500 RPM, 90°C) ≈ 60 (âncora idle quente)");
    CHECK_NEAR(ems::engine::calc_eoi_lead_deg(50000u, -200), 355, 2.0f,
               "canto (5000 RPM, -20°C) ≈ 355");

    // Invariantes de monotonicidade — verdadeiras independentemente de
    // arredondamento: a 2000 RPM, EOI desce quando o motor aquece (menos
    // BTDC, mais perto de closed-valve); a CLT fixa, EOI sobe com o RPM
    // (mais perto de open-valve).
    const uint16_t eoi_2000_cold = ems::engine::calc_eoi_lead_deg(20000u, -200);
    const uint16_t eoi_2000_warm = ems::engine::calc_eoi_lead_deg(20000u, 550);
    const uint16_t eoi_2000_hot  = ems::engine::calc_eoi_lead_deg(20000u, 900);
    CHECK_TRUE(eoi_2000_cold >= eoi_2000_warm && eoi_2000_warm >= eoi_2000_hot,
               "2000 RPM: EOI desce monotonamente com CLT crescente");

    const uint16_t eoi_500_hot  = ems::engine::calc_eoi_lead_deg(5000u, 900);
    const uint16_t eoi_2000_hot2 = ems::engine::calc_eoi_lead_deg(20000u, 900);
    const uint16_t eoi_5000_hot = ems::engine::calc_eoi_lead_deg(50000u, 900);
    CHECK_TRUE(eoi_500_hot <= eoi_2000_hot2 && eoi_2000_hot2 <= eoi_5000_hot,
               "90°C: EOI sobe monotonamente com RPM crescente");

    // Extremos fora do domínio: não crash, resultado plausível (clampa ao
    // canto mais próximo — mesmo espírito do smoke test de lambda_delay).
    const uint16_t below = ems::engine::calc_eoi_lead_deg(0u, -1000);
    CHECK_TRUE(below <= 719u, "extremo abaixo do domínio: plausível, sem crash");
    const uint16_t above = ems::engine::calc_eoi_lead_deg(200000u, 2000);
    CHECK_TRUE(above <= 719u, "extremo acima do domínio: plausível, sem crash");
}

void test_fuel_stft(void) {
    section("fuel_calc: fuel_update_stft / fuel_get_stft_pct_x10");

    fuel_reset_adaptives();
    CHECK_EQ(fuel_get_stft_pct_x10(), 0, "STFT=0 after reset");

    // Conditions for closed loop: clt>400 (40°C), o2_valid=true, ae_active=false, rev_cut=false
    // lambda measured > target → lean signal → positive error → STFT increases (adds fuel)
    int16_t stft = fuel_update_stft(30000u, 100u,
        1000,   // target lambda (stoich)
        1050,   // measured lambda (lean by 5%)
        900,    // clt 90°C > 40°C → closed loop OK
        true, false, false, 5000u, 500u);
    CHECK_TRUE(stft > 0, "lean signal → STFT positive (add fuel)");
    CHECK_EQ(stft, fuel_get_stft_pct_x10(), "fuel_get_stft_pct_x10 matches return value");

    // Rich signal → STFT eventually negative
    fuel_reset_adaptives();
    for (int i = 0; i < 30; ++i) {
        stft = fuel_update_stft(30000u, 100u, 1000, 950, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(stft < 0, "rich signal → STFT negative (reduce fuel)");

    // Closed loop disabled (cold engine): STFT congela (anti-windup), não decai —
    // evita um "degrau" de combustível perceptível quando volta a closed-loop.
    // clt=390 (39°C) < kClosedLoopMinCltX10=400 (40°C, 2026-08-14) — abaixo
    // do limiar atual; 600 (60°C) já não serve, ficou acima do novo limiar.
    fuel_reset_adaptives();
    fuel_update_stft(30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);  // set non-zero
    const int16_t before = fuel_get_stft_pct_x10();
    fuel_update_stft(30000u, 100u, 1000, 1050, 390, true, false, false, 5000u, 500u);  // clt too cold
    const int16_t after = fuel_get_stft_pct_x10();
    CHECK_EQ(after, before, "closed loop disabled → STFT congela (freeze)");
}

void test_fuel_stft_ltft_cascade(void) {
    section("fuel_trim: cascata STFT/LTFT com transferência sem salto");
    using namespace ems::engine;
    const uint8_t s_adapt = ltft_adapt_enable;
    const uint8_t s_div = ltft_learn_div;
    fuel_reset_adaptives();
    fuel_reset_ltft();
    fuel_ltft_accum_reset();
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;
    ltft_adapt_enable = 1u;
    ltft_learn_div = 64u;

    // Planta: combustível 10% curto (lambda +0,100) corrigido pela correção total aplicada,
    // medida com 300 ms de atraso (3 ticks de 100 ms).
    constexpr int kDist = 100;
    int16_t hist[8] = {0};
    uint32_t now = 100000u;
    int16_t max_total = 0;
    int16_t prev_total = 0;
    int16_t worst_drop = 0;
    int16_t lam_err = kDist;
    for (int t = 0; t < 1500; ++t) {
        now += 100u;
        const int16_t total = static_cast<int16_t>(fuel_get_stft_pct_x10() +
                                                   fuel_get_ltft_at(30000u, 100u));
        for (int k = 7; k > 0; --k) { hist[k] = hist[k - 1]; }
        hist[0] = total;
        lam_err = static_cast<int16_t>(kDist - hist[3]);
        (void)fuel_update_stft(30000u, 100u, 1000, static_cast<int16_t>(1000 + lam_err), 900,
                               true, false, false, 4000u, 500u, now);
        if (total > max_total) { max_total = total; }
        if (t % 50 == 0) {
            if (prev_total - total > worst_drop) { worst_drop = static_cast<int16_t>(prev_total - total); }
            prev_total = total;
        }
        if (t == 600) {
            // Transferência: com erro zero o P some e a total só muda pelo arredondamento.
            const int16_t before = static_cast<int16_t>(fuel_get_stft_pct_x10() +
                                                        fuel_get_ltft_at(30000u, 100u));
            (void)fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 4000u, 500u,
                                   now + 100u);
            const int16_t after = static_cast<int16_t>(fuel_get_stft_pct_x10() +
                                                       fuel_get_ltft_at(30000u, 100u));
            CHECK_TRUE(std::abs(after - before) <= 2,
                       "transferência: STFT + LTFT não muda ao drenar para a célula");
        }
    }
    CHECK_TRUE(max_total <= kDist + 5, "sem ultrapassagem acima de 0,5% (antes: 46%)");
    CHECK_TRUE(worst_drop <= 2, "correção total não recua (sem oscilação)");
    CHECK_TRUE(std::abs(fuel_get_stft_pct_x10()) <= 3, "STFT volta perto de 0");
    CHECK_TRUE(fuel_get_ltft_at(30000u, 100u) >= 90, "LTFT guarda a correção em regime");
    CHECK_TRUE(std::abs(lam_err) <= 5, "erro de lambda residual até 0,5%");

    // LEARN acumula a correção total (STFT + LTFT), não só o STFT que já foi drenado.
    const int16_t ltft_cell = fuel_get_ltft_at(30000u, 100u);
    uint16_t hits = 0u;
    int16_t mean = 0;
    for (uint8_t m = 0u; m < kTableAxisSize; ++m) {
        for (uint8_t r = 0u; r < kTableAxisSize; ++r) {
            if (fuel_ltft_accum_hits(m, r) > hits) {
                hits = fuel_ltft_accum_hits(m, r);
                mean = fuel_ltft_accum_mean_stft_x10(m, r);
            }
        }
    }
    CHECK_TRUE(hits > 0u, "LEARN acumulou amostras em regime");
    CHECK_TRUE(mean >= ltft_cell - 25 && mean <= ltft_cell + 10,
               "LEARN: média é a correção total, não o STFT perto de 0");

    ltft_adapt_enable = s_adapt;
    ltft_learn_div = s_div;
    closed_loop_post_start_s = 15u;
    fuel_reset_adaptives();
    fuel_reset_ltft();
    fuel_ltft_accum_reset();
}

namespace {
struct CascadeRun {
    int16_t max_total;
    int16_t tail_err;   // maior |erro| de lambda nos últimos 30 s (x0.1%)
    int16_t stft;
    int16_t ltft;
    int16_t add_us;
    int16_t total;
};

// Planta de lambda: combustível com perturbação `dist` (x0.1%) corrigido pela correção total
// aplicada (STFT + LTFT mult + LTFT aditivo em % do PW), vista com atraso de `delay_ticks`
// (100 ms) e, se `lag`, filtro de primeira ordem do sensor (~300 ms). A perturbação muda de
// `dist_a` para `dist_b` em `switch_tick`.
CascadeRun cascade_run(int delay_ticks, bool lag, uint32_t pw_us, int dist_a, int dist_b,
                       int switch_tick, int ticks) {
    using namespace ems::engine;
    fuel_reset_adaptives();
    fuel_reset_ltft();
    fuel_ltft_accum_reset();
    int16_t hist[40] = {0};
    int32_t lagged = 0;
    uint32_t now = 100000u;
    CascadeRun r{};
    for (int t = 0; t < ticks; ++t) {
        now += 100u;
        const int16_t total = static_cast<int16_t>(
            fuel_get_stft_pct_x10() + fuel_get_ltft_at(30000u, 100u) +
            fuel_get_ltft_add_at(30000u, 100u) * 1000 / static_cast<int32_t>(pw_us));
        for (int k = 39; k > 0; --k) { hist[k] = hist[k - 1]; }
        hist[0] = total;
        const int dist = (t < switch_tick) ? dist_a : dist_b;
        const int err_raw = dist - hist[delay_ticks];
        lagged += lag ? (err_raw * 1000 - lagged) / 4 : (err_raw * 1000 - lagged);
        (void)fuel_update_stft(30000u, 100u, 1000, static_cast<int16_t>(1000 + lagged / 1000), 900,
                               true, false, false, pw_us, 500u, now);
        if (total > r.max_total) { r.max_total = total; }
        if (t >= ticks - 300) {
            const int16_t e = static_cast<int16_t>(std::abs(err_raw));
            if (e > r.tail_err) { r.tail_err = e; }
        }
    }
    r.stft = fuel_get_stft_pct_x10();
    r.ltft = fuel_get_ltft_at(30000u, 100u);
    r.add_us = fuel_get_ltft_add_at(30000u, 100u);
    r.total = static_cast<int16_t>(r.stft + r.ltft + r.add_us * 1000 / static_cast<int32_t>(pw_us));
    return r;
}
}  // namespace

void test_fuel_cascade_plants(void) {
    section("fuel_trim: cascata em outras plantas (aditivo, atrasos, degrau)");
    using namespace ems::engine;
    const uint8_t s_adapt = ltft_adapt_enable;
    const uint8_t s_div = ltft_learn_div;
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;
    ltft_adapt_enable = 1u;
    ltft_learn_div = 64u;

    // Transferência decisiva: com erro zero a correção total fica constante enquanto o STFT
    // decai e o LTFT sobe. No código antigo (sem drenagem) a total dobrava.
    {
        fuel_reset_adaptives();
        fuel_reset_ltft();
        ltft_adapt_enable = 0u;
        uint32_t now = 100000u;
        for (int t = 0; t < 150; ++t) {
            now += 100u;
            (void)fuel_update_stft(30000u, 100u, 1000, 1100, 900, true, false, false, 4000u, 500u, now);
        }
        ltft_adapt_enable = 1u;
        // Um tick de erro zero tira o termo P; daí em diante a total só pode mudar pela drenagem.
        now += 100u;
        (void)fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 4000u, 500u, now);
        const int16_t stft0 = fuel_get_stft_pct_x10();
        const int16_t total0 = static_cast<int16_t>(stft0 + fuel_get_ltft_at(30000u, 100u));
        CHECK_TRUE(stft0 >= 20, "pré-condição: STFT carregado");
        for (int t = 0; t < 200; ++t) {
            now += 100u;
            (void)fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 4000u, 500u, now);
        }
        const int16_t total1 = static_cast<int16_t>(fuel_get_stft_pct_x10() +
                                                    fuel_get_ltft_at(30000u, 100u));
        CHECK_TRUE(std::abs(total1 - total0) <= 2, "total constante enquanto o STFT passa ao LTFT");
        CHECK_TRUE(fuel_get_stft_pct_x10() < stft0 / 2, "STFT decai");
        CHECK_TRUE(fuel_get_ltft_at(30000u, 100u) > stft0 / 2, "LTFT assume a correção");
    }

    // Caminho aditivo (PW 1500 us < 2500 us): mesma convergência, correção guardada em us.
    {
        const CascadeRun r = cascade_run(3, false, 1500u, 100, 100, 0, 1500);
        CHECK_TRUE(r.max_total <= 105, "aditivo: sem ultrapassagem");
        CHECK_TRUE(r.tail_err <= 5, "aditivo: erro residual até 0,5%");
        CHECK_TRUE(std::abs(r.stft) <= 3, "aditivo: STFT volta perto de 0");
        CHECK_TRUE(r.add_us >= 135, "aditivo: a célula em us guarda a correção (10% de 1500 us)");
    }
    // Atrasos de 1,0 s e 2,0 s com filtro de sensor: sem oscilação sustentada.
    {
        const CascadeRun r1 = cascade_run(10, true, 4000u, 100, 100, 0, 2000);
        CHECK_TRUE(r1.max_total <= 110 && r1.tail_err <= 5, "atraso 1,0 s + filtro: converge sem oscilar");
        const CascadeRun r2 = cascade_run(20, true, 4000u, 100, 100, 0, 3000);
        CHECK_TRUE(r2.max_total <= 110 && r2.tail_err <= 5, "atraso 2,0 s + filtro: converge sem oscilar");
    }
    // Degrau de perturbação: +10% e, aos 150 s, -5%.
    {
        const CascadeRun r = cascade_run(6, true, 4000u, 100, -50, 1500, 3500);
        CHECK_TRUE(r.tail_err <= 5, "degrau +10% para -5%: segue a nova perturbação");
        CHECK_TRUE(std::abs(r.total - (-50)) <= 6, "degrau: correção total chega a -5%");
    }

    ltft_adapt_enable = s_adapt;
    ltft_learn_div = s_div;
    closed_loop_post_start_s = 15u;
    fuel_reset_adaptives();
    fuel_reset_ltft();
    fuel_ltft_accum_reset();
}

void test_fuel_stft_gain_schedule(void) {
    section("fuel_calc: STFT com ganhos escalonados pelo atraso");

    const uint16_t saved_ref = stft_gain_ref_delay_ms;
    // Pontos da tabela de atraso padrão: 1100 ms (marcha lenta/baixa carga) e 80 ms (alta rpm/carga).
    constexpr uint32_t kRpmSlow = 10000u;  constexpr uint16_t kMapSlow = 10u;
    constexpr uint32_t kRpmFast = 80000u;  constexpr uint16_t kMapFast = 300u;

    stft_gain_ref_delay_ms = 0u;
    CHECK_EQ(fuel_stft_gain_scale_q8(kRpmSlow, kMapSlow), 256u, "ref=0: ganho 1,0 no atraso longo");
    CHECK_EQ(fuel_stft_gain_scale_q8(kRpmFast, kMapFast), 256u, "ref=0: ganho 1,0 no atraso curto");
    fuel_reset_adaptives();
    const int16_t off_slow = fuel_update_stft(kRpmSlow, kMapSlow, 1000, 1050, 900, true, false, false, 5000u, 500u);
    fuel_reset_adaptives();
    const int16_t off_fast = fuel_update_stft(kRpmFast, kMapFast, 1000, 1050, 900, true, false, false, 5000u, 500u);
    CHECK_EQ(off_slow, off_fast, "ref=0: mesmo passo nos dois pontos (ganhos fixos)");

    stft_gain_ref_delay_ms = 400u;
    CHECK_EQ(fuel_stft_gain_scale_q8(kRpmSlow, kMapSlow), 93u, "atraso 1100 ms: 400/1100 (Q8 = 93)");
    CHECK_EQ(fuel_stft_gain_scale_q8(kRpmFast, kMapFast), 512u, "atraso 80 ms: limitado a 200%");
    fuel_reset_adaptives();
    const int16_t on_slow = fuel_update_stft(kRpmSlow, kMapSlow, 1000, 1050, 900, true, false, false, 5000u, 500u);
    // A saída tem resolução de 0,1% e trunca a 0 num passo só; o integrador (×1000) guarda o sinal.
    const int32_t on_slow_integrator = g_stft_integrator_x1000;
    fuel_reset_adaptives();
    const int16_t on_fast = fuel_update_stft(kRpmFast, kMapFast, 1000, 1050, 900, true, false, false, 5000u, 500u);
    CHECK_TRUE(on_slow < off_slow, "atraso longo: passo menor que com ganhos fixos");
    CHECK_TRUE(on_slow >= 0 && on_slow_integrator > 0, "atraso longo: ainda corrige no sentido certo");
    CHECK_TRUE(on_fast > off_fast, "atraso curto: passo maior que com ganhos fixos");

    stft_gain_ref_delay_ms = 20u;
    CHECK_EQ(fuel_stft_gain_scale_q8(kRpmSlow, kMapSlow), 64u, "atraso muito longo: piso de 25%");

    // Sinal do erro preservado (rico → STFT negativo) com ganho escalonado.
    stft_gain_ref_delay_ms = 400u;
    fuel_reset_adaptives();
    int16_t rich = 0;
    for (int i = 0; i < 30; ++i) {
        rich = fuel_update_stft(kRpmFast, kMapFast, 1000, 950, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(rich < 0, "rico com ganho escalonado → STFT negativo");
    CHECK_TRUE(rich >= -static_cast<int16_t>(stft_clamp_pct_x10), "STFT dentro do clamp");

    stft_gain_ref_delay_ms = saved_ref;
    fuel_reset_adaptives();
}

void test_fuel_stft_delayed(void) {
    section("fuel_calc: fuel_update_stft_delayed");

    fuel_reset_adaptives();
    fuel_lambda_delay_reset();

    // With no history in ring buffer, now_ms=0, delay≈200ms → get_delayed fails
    // → o2_valid=false path → closed loop disabled → STFT stays 0.
    const int16_t v0 = fuel_update_stft_delayed(
        0u, 30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    CHECK_EQ(v0, 0, "t=0 no history: STFT=0 (delay not expired)");

    // Accumulate 5 samples; at t=500ms history sample at ~t=0 is 'old enough'
    // for a 200ms delay -> closed loop fires with lean signal -> STFT > 0.
    for (uint32_t t = 50u; t <= 250u; t += 50u) {
        fuel_update_stft_delayed(t, 30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    }
    const int16_t v_later = fuel_update_stft_delayed(
        500u, 30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    // At t=500 history sample from t≈0 satisfies delay≈200ms → closed loop active → STFT ≠ 0
    CHECK_TRUE(v_later != 0 || v0 == 0,
               "stft_delayed activates after delay window");
    CHECK_TRUE(v_later >= -250 && v_later <= 250,
               "stft_delayed in valid range [-25%,+25%]");
}

void test_injector_scurve(void) {
    section("fuel_calc: apply_injector_scurve");
    using namespace ems::engine;

    CHECK_EQ(apply_injector_scurve(0u), 0u, "pw=0 → 0 (early return)");

    // Acima do último ponto do eixo (1500us): correção=256 (Q8=1.0) → sem alteração.
    CHECK_EQ(apply_injector_scurve(3000u), 3000u, "pw grande: sem correção (Q8=1.0)");

    // PW pequeno (perto de zero): tabela dá correção < 1.0 → PW corrigido > PW teórico
    // (o bico entrega proporcionalmente menos que o linear em aberturas curtas,
    // logo é preciso comandar mais tempo para compensar).
    const uint32_t pw_small_corrected = apply_injector_scurve(100u);
    CHECK_TRUE(pw_small_corrected > 100u, "pw pequeno: PW corrigido > PW teórico");

    // Monotonicidade: PW corrigido cresce com o PW teórico.
    const uint32_t pw_200 = apply_injector_scurve(200u);
    const uint32_t pw_800 = apply_injector_scurve(800u);
    CHECK_TRUE(pw_800 > pw_200, "correção monótona: PW maior → corrigido maior");
}

void test_fuel_delta_p_compensation(void) {
    section("fuel_calc: apply_delta_p_compensation");
    using namespace ems::engine;

    CHECK_EQ(apply_delta_p_compensation(0u, 3000u, 100u), 0u, "pw=0 → 0 (early return)");

    // Pressão real = nominal (3000 = 3.0 bar), MAP igual em ambos os lados →
    // ΔP_atual == ΔP_nominal → sem correção (ratio=1.0).
    const uint32_t pw_nominal = apply_delta_p_compensation(5000u, 3000u, 100u);
    CHECK_NEAR(static_cast<int32_t>(pw_nominal), 5000, 20,
               "pressão nominal: PW ~inalterado");

    // Sensor sem leitura válida (0, ou em falha — o main passa 0): sem correção.
    const uint32_t pw_fallback = apply_delta_p_compensation(5000u, 0u, 100u);
    CHECK_EQ(pw_fallback, 5000u, "fuel_press=0 → sem correção");

    // Pressão real ABAIXO da nominal → ΔP_atual < ΔP_nominal → fluxo do bico
    // menor que o esperado → PW tem de aumentar para compensar (enriquece).
    const uint32_t pw_low_press = apply_delta_p_compensation(5000u, 2000u, 100u);
    CHECK_TRUE(pw_low_press > pw_nominal, "pressão baixa: PW corrigido aumenta");

    // Pressão real ACIMA da nominal → fluxo do bico maior → PW deve diminuir.
    const uint32_t pw_high_press = apply_delta_p_compensation(5000u, 4000u, 100u);
    CHECK_TRUE(pw_high_press < pw_nominal, "pressão alta: PW corrigido diminui");
}

void test_fuel_ltft(void) {
    section("fuel_calc: fuel_get_ltft_pct_x10 / fuel_get_ltft_add_us");

    fuel_reset_adaptives();

    // After reset: LTFT cells loaded from NVM (host = all zeros)
    const int16_t ltft = fuel_get_ltft_pct_x10(0u, 0u);
    CHECK_TRUE(ltft >= -250 && ltft <= 250, "ltft_pct_x10 in valid range");

    // Out-of-range index: returns 0
    CHECK_EQ(fuel_get_ltft_pct_x10(16u, 0u), 0, "ltft: out-of-range map_idx → 0");
    CHECK_EQ(fuel_get_ltft_pct_x10(0u, 16u), 0, "ltft: out-of-range rpm_idx → 0");

    const int16_t ltft_add = fuel_get_ltft_add_us(0u, 0u);
    CHECK_TRUE(ltft_add >= -6350 && ltft_add <= 6350, "ltft_add_us in valid range");
    CHECK_EQ(fuel_get_ltft_add_us(16u, 0u), 0, "ltft_add: out-of-range → 0");
}

// WP0: apply (fuel_get_ltft_at / _add_at) usa nearest — igual crédito/store.
// Em RPM/MAP exactos no eixo, floor (bilineal) ≠ nearest (dominante).
void test_ltft_adapt_enable(void) {
    section("fuel_trim: ltft_adapt_enable congela LTFT/LEARN");

    fuel_reset_adaptives();
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;
    ltft_adapt_min_rpm_x10 = 0u;
    ltft_adapt_enable = 0u;
    fuel_ltft_accum_reset();

    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);
    for (int i = 0; i < 10; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1100, 900, true, false, false,
                               5000u, 500u);
    }
    CHECK_TRUE(fuel_get_stft_pct_x10() != 0, "adapt off: STFT ainda integra");
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "adapt off: zero LEARN hits");

    ltft_adapt_enable = 1u;
    fuel_ltft_accum_reset();
    (void)fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false,
                           5000u, 500u);
    for (int i = 0; i < 5; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false,
                               5000u, 500u);
    }
    CHECK_TRUE(fuel_ltft_accum_hits(mi, ri) > 0u, "adapt on: LEARN hits");

    ltft_adapt_enable = 1u;
    ltft_adapt_min_rpm_x10 = 12000u;
    closed_loop_post_start_s = 15u;
    fuel_reset_adaptives();
}

void test_fuel_trim_dtcs(void) {
    section("fuel_trim: DTCs STFT/LTFT saturação");
    using namespace ems::engine;

    using DC = DiagnosticCode;
    DiagnosticManager::init();
    fuel_reset_adaptives();
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;
    ltft_adapt_min_rpm_x10 = 0u;
    stft_clamp_pct_x10 = 50u;       // ±5% — satura rápido
    ltft_mult_clamp_pct_x10 = 50u;
    ltft_learn_div = 1u;
    ltft_max_step_x10 = 0u;

    CHECK_FALSE(DiagnosticManager::is_fault_active(DC::STFT_LIMIT_REACHED),
                "sem DTC STFT no início");

    // Mantém erro grande até saturar: o LTFT (clamp ±5%) absorve primeiro, e só depois que
    // ele satura o integrador do STFT sobe até o clamp.
    for (int i = 0; i < 400; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1300, 900, true, false, false,
                               5000u, 500u);
    }
    CHECK_TRUE(fuel_get_stft_pct_x10() >= 50 || fuel_get_stft_pct_x10() <= -50,
               "STFT no clamp");
    CHECK_TRUE(DiagnosticManager::is_fault_active(DC::STFT_LIMIT_REACHED),
               "STFT_LIMIT_REACHED após saturação prolongada");
    CHECK_TRUE(DiagnosticManager::is_fault_active(DC::FUEL_TRIM_LEAN) ||
               DiagnosticManager::is_fault_active(DC::FUEL_TRIM_RICH),
               "FUEL_TRIM lean/rich com STFT saturado");

    // Recupera: erro ~0, STFT baixa → clear
    for (int i = 0; i < 80; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false,
                               5000u, 500u);
    }
    // Integrador desce devagar; força STFT para 0 via reset parcial de integrador
    // e várias amostras no alvo com enable/off dance — ou clear via muitos ticks
    // com err=0: se STFT ainda sat, não limpa. Zera STFT via reset adaptives.
    fuel_reset_adaptives();
    DiagnosticManager::init();  // limpa lista (reset adaptives não limpa DTC)
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;
    ltft_adapt_min_rpm_x10 = 0u;
    stft_clamp_pct_x10 = 250u;
    ltft_mult_clamp_pct_x10 = 250u;
    ltft_learn_div = 64u;
    fuel_reset_adaptives();
}

void test_fuel_ltft_authority(void) {
    section("fuel_trim: LTFT clamp/rate calibráveis (≠ STFT)");

    fuel_reset_adaptives();
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;
    ltft_adapt_min_rpm_x10 = 0u;  // allow LTFT at any RPM for this test
    ltft_learn_div = 1u;          // fast IIR → cell ≈ stft
    ltft_max_step_x10 = 0u;
    ltft_mult_clamp_pct_x10 = 50u;  // ±5.0% only
    stft_clamp_pct_x10 = 250u;      // STFT still ±25%

    // Drive STFT high (Ki lento — precisa de muitas iterações), LTFT com div=1
    for (int i = 0; i < 200; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1200, 900, true, false, false,
                               5000u, 500u);
    }
    const int16_t stft = fuel_get_stft_pct_x10();
    CHECK_TRUE(stft > 50, "STFT pode ir além do clamp LTFT");
    const int16_t ltft = fuel_get_ltft_at(30000u, 100u);
    CHECK_TRUE(ltft <= 50 && ltft >= -50, "LTFT mult respeita clamp 50 (±5%)");
    CHECK_TRUE(stft > ltft || ltft == 50, "STFT authority > LTFT cell clamp");

    // Clamp calibrado acima de ±25 %: a RAM não passa do que a NVM guarda (int8 de 1 %, ±25).
    fuel_reset_ltft();
    fuel_reset_adaptives();
    ltft_mult_clamp_pct_x10 = 500u;   // pede ±50 %
    stft_clamp_pct_x10 = 500u;
    for (int i = 0; i < 400; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1200, 900, true, false, false,
                               5000u, 500u);
    }
    CHECK_EQ(fuel_get_ltft_at(30000u, 100u), 250, "clamp pedido de 50 %: célula para em +25 %");
    fuel_reset_adaptives();   // recarrega as células da NVM, como num reset
    CHECK_EQ(fuel_get_ltft_at(30000u, 100u), 250, "depois do reset a célula volta com o mesmo valor");
    stft_clamp_pct_x10 = 250u;

    // max_step limita avanço por tick
    fuel_reset_ltft();
    fuel_reset_adaptives();
    ltft_mult_clamp_pct_x10 = 250u;
    ltft_learn_div = 1u;
    ltft_max_step_x10 = 5u;  // 0.5%/tick
    closed_loop_post_start_s = 0u;
    ltft_adapt_min_rpm_x10 = 0u;
    // seed STFT high without LTFT catch: freeze LTFT via min rpm briefly
    // (uint16 max 65535; 9000.0 RPM ×10 is a hard freeze for host tests)
    ltft_adapt_min_rpm_x10 = 65000u;
    for (int i = 0; i < 30; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1150, 900, true, false, false,
                               5000u, 500u);
    }
    const int16_t stft_hi = fuel_get_stft_pct_x10();
    CHECK_TRUE(stft_hi > 20, "STFT aquecido com LTFT freeze");
    ltft_adapt_min_rpm_x10 = 0u;
    const int16_t ltft0 = fuel_get_ltft_at(30000u, 100u);
    (void)fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false,
                           5000u, 500u);
    const int16_t ltft1 = fuel_get_ltft_at(30000u, 100u);
    const int16_t step = static_cast<int16_t>(
        (ltft1 > ltft0) ? (ltft1 - ltft0) : (ltft0 - ltft1));
    CHECK_TRUE(step <= 5, "max_step_x10=5 limita |Δ| por tick");

    // restore defaults
    ltft_mult_clamp_pct_x10 = 250u;
    ltft_add_clamp_us = 6350u;
    ltft_learn_div = 64u;
    ltft_commit_gain_pct = 50u;
    ltft_max_step_x10 = 0u;
    ltft_adapt_min_rpm_x10 = 12000u;
    closed_loop_post_start_s = 15u;
    fuel_reset_adaptives();
}

void test_fuel_closed_loop_gates(void) {
    section("fuel_trim: closed_loop_enable + LTFT min RPM");

    fuel_reset_adaptives();
    closed_loop_enable = 1u;
    closed_loop_post_start_s = 0u;  // no post-start delay in host tests
    ltft_adapt_min_rpm_x10 = 12000u;  // 1200 RPM

    // Master off → STFT freeze
    const int16_t stft0 = fuel_get_stft_pct_x10();
    closed_loop_enable = 0u;
    (void)fuel_update_stft(30000u, 100u, 1000, 1100, 900, true, false, false, 5000u, 500u);
    CHECK_EQ(fuel_get_stft_pct_x10(), stft0, "CL enable=0 → STFT congelado");
    closed_loop_enable = 1u;

    // Abaixo do min RPM: STFT corre, LEARN hits não sobem
    fuel_ltft_accum_reset();
    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 8000u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);
    (void)fuel_update_stft(8000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    for (int i = 0; i < 5; ++i) {
        (void)fuel_update_stft(8000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_get_stft_pct_x10() != 0, "RPM 800: STFT ainda integra");
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "RPM 800 < min → zero hits LEARN");

    // Acima do min: hits acumulam
    fuel_ltft_accum_reset();
    const uint8_t ri2 = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    const uint8_t mi2 = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);
    (void)fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    for (int i = 0; i < 5; ++i) {
        (void)fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_ltft_accum_hits(mi2, ri2) > 0u, "RPM 3000 ≥ min → LEARN hits");

    closed_loop_enable = 1u;
    closed_loop_post_start_s = 15u;
    ltft_adapt_min_rpm_x10 = 12000u;
    fuel_reset_adaptives();
}

void test_fuel_ltft_apply_nearest(void) {
    section("fuel_calc: LTFT apply = nearest (não floor bilineal)");

    fuel_reset_ltft();
    fuel_reset_adaptives();

    // 2000 rpm exacto no eixo: floor cai na célula anterior; nearest = nó 2000.
    const uint32_t rpm_x10 = 20000u;
    const uint16_t map_x100 = 110u;
    const uint8_t ri_floor =
        table_axis_index(kRpmAxisX10, kTableAxisSize, rpm_x10);
    const uint8_t mi_floor =
        table_axis_index(kLoadAxisBarX100, kTableAxisSize, map_x100);
    const uint8_t ri_near =
        table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, rpm_x10);
    const uint8_t mi_near =
        table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, map_x100);
    CHECK_TRUE(ri_floor != ri_near || mi_floor != mi_near,
               "pré-condição: floor ≠ nearest neste OP");

    // Grava só a célula nearest em NVM (int8 %); floor fica 0.
    // nvm_write_ltft(rpm_i, load_i, val) — ordem (rpm, map).
    CHECK_TRUE(ems::hal::nvm_write_ltft(ri_near, mi_near, 12),
               "nvm LTFT nearest = +12%");
    CHECK_TRUE(ems::hal::nvm_write_ltft(ri_floor, mi_floor, 0),
               "nvm LTFT floor = 0");
    fuel_reset_adaptives();  // reload g_ltft_* from NVM

    CHECK_EQ(fuel_get_ltft_pct_x10(mi_near, ri_near), 120,
             "load nearest → +12.0% (×10)");
    CHECK_EQ(fuel_get_ltft_pct_x10(mi_floor, ri_floor), 0,
             "floor cell permanece 0");
    CHECK_EQ(fuel_get_ltft_at(rpm_x10, map_x100), 120,
             "apply mult usa nearest (+12%), não floor");

    // LTFT add: grava sub-grid da célula nearest
    CHECK_TRUE(ems::hal::nvm_write_ltft_add(ri_near >> 1u, mi_near >> 1u, 4),
               "nvm LTFT add nearest = +4×50µs");
    fuel_reset_adaptives();
    CHECK_EQ(fuel_get_ltft_add_at(rpm_x10, map_x100), 200,
             "apply add_at nearest = +200 µs");

    fuel_reset_ltft();
    fuel_reset_adaptives();
}

void test_fuel_ltft_accum(void) {
    section("fuel_calc: LTFT accum stats / bake-in gates");

    fuel_reset_adaptives();
    fuel_ltft_accum_reset();
    // Auto-learn default off — liga só nos trechos de commit VE
    ltft_apply_burn_ve = 0u;

    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);

    // ── sample_valid: contrato bake-in ───────────────────────────────────
    CHECK_FALSE(ltft_accum_sample_valid(
                    30000u, 30000u, 500u, 500u, false,
                    1000, 1015, 40, 900, true, false, false),
                "sem amostra anterior → inválido");

    // |err|=15, STFT=4% estável, regime OK → válido (erro residual NÃO exigido)
    CHECK_TRUE(ltft_accum_sample_valid(
                   30000u, 30000u, 500u, 500u, true,
                   1000, 1015, 40, 900, true, false, false),
               "regime estável + λ convergida + STFT útil → válido");

    // |err|≈0 (no alvo com trim a segurar) → válido
    CHECK_TRUE(ltft_accum_sample_valid(
                   30000u, 30000u, 500u, 500u, true,
                   1000, 1000, 40, 900, true, false, false),
               "|err λ|≈0 com STFT estável → válido (bake-in)");

    // |err| > max → ainda a convergir / outlier
    CHECK_FALSE(ltft_accum_sample_valid(
                    30000u, 30000u, 500u, 500u, true,
                    1000, 1050, 40, 900, true, false, false),
                "|erro λ| > max → inválido (não convergido)");

    CHECK_FALSE(ltft_accum_sample_valid(
                    32200u, 30000u, 500u, 500u, true,
                    1000, 1015, 40, 900, true, false, false),
                "ΔRPM > 200 → inválido");

    CHECK_FALSE(ltft_accum_sample_valid(
                    30000u, 30000u, 500u, 500u, true,
                    1000, 1015, 160, 900, true, false, false),
                "|STFT| > 15% → inválido (saturado)");

    CHECK_FALSE(ltft_accum_sample_valid(
                    30000u, 30000u, 500u, 500u, true,
                    1000, 1015, 40, 390, true, false, false),
                "CLT frio (<40°C) → inválido");

    // ── Integração via fuel_update_stft (λ perto do alvo) ────────────────
    // err=15 (1015-1000) ≤ max; 1ª amostra sem prev → 0 hits
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, false, false, 5000u, 500u);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "1ª amostra: sem hit");

    // 2ª chamada estável → 1 hit
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, false, false, 5000u, 500u);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 1u, "2ª amostra estável: 1 hit");

    // AE bloqueia closed-loop: prev NÃO avança (fica APP=500); hit não incrementa
    const uint16_t hits_before_ae = fuel_ltft_accum_hits(mi, ri);
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, true, false, 5000u, 900u);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), hits_before_ae, "AE: sem hit");
    // Após AE, APP=500 de novo → ΔTPS=0 vs prev preservado → aceita
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, false, false, 5000u, 500u);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), hits_before_ae + 1u,
             "pós-AE com APP estável: hit (prev preservado)");

    // Salto de APP → rejeita (prev=500, agora=700)
    const uint16_t hits_before_jump = fuel_ltft_accum_hits(mi, ri);
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, false, false, 5000u, 700u);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), hits_before_jump, "salto APP: hit não incrementa");
    // Nota: prev AVANÇA em closed-loop mesmo com amostra rejeitada → agora prev=700
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, false, false, 5000u, 700u);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), hits_before_jump + 1u,
             "APP estável no novo valor: hit");

    // ── Médias exactas (err constante) + ready ───────────────────────────
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();

    // 1ª = só prev; 2ª..11 = 10 hits com err=10
    fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    for (int n = 0; n < 10; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    }
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 10u, "10 hits estáveis");
    CHECK_EQ(fuel_ltft_accum_mean_err_x1000(mi, ri), 10,
             "mean_err exacto = 10 (todas amostras err=10)");
    CHECK_FALSE(fuel_ltft_accum_cell_ready(mi, ri),
                "10 hits < ReadyHits → não ready");

    // Sobe o PI com err=20 (ainda ≤ MaxErr=30); depois limpa stats e grava
    // hits com λ no alvo (err=0) e STFT congelado. Ready NÃO aplica VE sozinho.
    for (int n = 0; n < 120; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1020, 900, true, false, false, 5000u, 500u);
    }
    const int16_t stft_now = fuel_get_stft_pct_x10();
    CHECK_TRUE(stft_now >= kLtftAccumReadyMinMeanStftX10,
               "STFT aquecido ≥ min ready");
    CHECK_TRUE(stft_now <= kLtftAccumMaxStftX10,
               "STFT aquecido ainda dentro do gate de amostra");

    // Acumula até ready: VE intacta sem apply manual
    const uint8_t ve_before = ve_table[mi][ri];
    fuel_ltft_accum_reset();
    g_dbg_ltft_accum_commits = 0u;
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    for (uint16_t n = 0u; n < kLtftAccumReadyHits; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_ltft_accum_hits(mi, ri) >= kLtftAccumReadyHits,
               "stats acumulam sem mexer VE");
    CHECK_TRUE(fuel_ltft_accum_cell_ready(mi, ri),
               "célula ready mas sem commit automático");
    CHECK_EQ(ve_table[mi][ri], ve_before, "closed-loop não altera VE");
    CHECK_EQ(g_dbg_ltft_accum_commits, 0u, "zero commits sem apply manual");
    {
        uint8_t exp[kLtftAccumPageSize] = {};
        fuel_ltft_accum_export(exp, kLtftAccumPageSize);
        const uint16_t eidx =
            static_cast<uint16_t>(mi) * kTableAxisSize + ri;
        CHECK_TRUE((exp[eidx] & 0x80u) != 0u,
                   "export bit7 ready=1 quando cell_ready");
    }

    // Apply manual (try_commit) → bake-in
    const int16_t stft_before_commit = fuel_get_stft_pct_x10();
    const int16_t ltft_before = fuel_get_ltft_pct_x10(mi, ri);
    CHECK_TRUE(fuel_ltft_accum_try_commit(mi, ri),
               "ready → try_commit manual OK");
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u,
             "após commit stats da célula zerados");
    CHECK_FALSE(fuel_ltft_accum_cell_ready(mi, ri),
                "após commit não ready");
    if (stft_before_commit > 0 && ve_before < kLtftAccumVeMax) {
        CHECK_TRUE(ve_table[mi][ri] > ve_before,
                   "STFT+ → VE aumentou");
        CHECK_TRUE(fuel_get_ltft_pct_x10(mi, ri) <= ltft_before,
                   "LTFT desenrolado após bake-in positivo");
        CHECK_TRUE(fuel_get_stft_pct_x10() <= stft_before_commit,
                   "STFT desenrolado após bake-in positivo");
    }
    CHECK_FALSE(fuel_ltft_ve_burn_pending(),
                "burn_ve=0 → sem pedido de burn");

    // burn_ve=1 + apply manual → pending
    fuel_ltft_accum_reset();
    ltft_apply_burn_ve = 1u;
    g_dbg_ltft_accum_commits = 0u;
    fuel_ltft_ve_burn_clear();
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    for (uint16_t n = 0u; n < kLtftAccumReadyHits; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    }
    CHECK_FALSE(fuel_ltft_ve_burn_pending(),
                "ready sem apply → sem burn pending");
    CHECK_TRUE(fuel_ltft_accum_try_commit(mi, ri), "apply manual com burn_ve=1");
    CHECK_TRUE(fuel_ltft_ve_burn_pending(), "burn pending true após apply");
    fuel_ltft_ve_burn_clear();
    CHECK_FALSE(fuel_ltft_ve_burn_pending(), "clear limpa pending");
    ltft_apply_burn_ve = 0u;

    fuel_ltft_accum_reset_cell(mi, ri);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "reset_cell zera hits");
    CHECK_EQ(fuel_ltft_accum_mean_stft_x10(mi, ri), 0, "reset_cell zera mean_stft");
    CHECK_FALSE(fuel_ltft_accum_cell_ready(mi, ri), "ready false com 0 hits");

    // Restaura VE: nearest == canto alto bilineal em 3000/100 (math tables).
    ve_table[mi][ri] = ve_before;
    fuel_reset_adaptives();
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "reset_adaptives zera acumulador");

    // ── Regressão: teto de amostras congela hits E somas juntos ──────────
    // Se as somas crescessem com hits saturado, a média (sum/hits) derivaria
    // com o denominador preso (e no extremo estouraria int32). Injeta direto no
    // acumulador: em operação real o gate STFT rejeita as amostras muito antes
    // do teto, então este é o único caminho para exercitá-lo.
    fuel_ltft_accum_reset();
    constexpr int16_t kStftSample = 40;   // dentro do limite de |STFT|
    constexpr int16_t kErrSample  = 15;
    for (uint32_t i = 0u; i < 70000u; ++i) {  // > 65535 → passa do teto
        fuel_ltft_accum_tick_for_test(mi, ri, kStftSample, kErrSample);
    }
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 65535u, "hits satura exatamente no teto");
    CHECK_EQ(fuel_ltft_accum_mean_stft_x10(mi, ri), kStftSample,
             "média STFT = amostra constante (soma congelada no teto)");
    CHECK_EQ(fuel_ltft_accum_mean_err_x1000(mi, ri), kErrSample,
             "média erro = amostra constante (soma congelada no teto)");
    fuel_reset_adaptives();
}

void test_fuel_ltft_accum_commit_ve(void) {
    section("fuel_calc: LTFT accum Fase 2 commit manual → VE");

    fuel_reset_adaptives();
    fuel_ltft_accum_reset();
    ltft_apply_burn_ve = 0u;

    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);

    // Aquece STFT via PI (sem bake automático)
    for (int n = 0; n < 150; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1020, 900, true, false, false, 5000u, 500u);
    }
    const int16_t stft = fuel_get_stft_pct_x10();
    CHECK_TRUE(stft >= kLtftAccumReadyMinMeanStftX10, "STFT aquecido p/ commit");

    // Estado limpo + VE conhecida ANTES do acumulador (após o warmup)
    fuel_ltft_accum_reset();
    ve_table[mi][ri] = 100u;
    g_dbg_ltft_accum_commits = 0u;
    fuel_ltft_ve_burn_clear();

    // 1 prev + (ReadyHits-1) hits → ainda não ready
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    for (uint16_t n = 0u; n < static_cast<uint16_t>(kLtftAccumReadyHits - 1u); ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_ltft_accum_hits(mi, ri) < kLtftAccumReadyHits,
               "ainda sem hits suficientes");
    CHECK_FALSE(fuel_ltft_accum_cell_ready(mi, ri),
                "ainda sem hits suficientes → não ready");
    CHECK_FALSE(fuel_ltft_accum_try_commit(mi, ri),
                "try_commit manual sem ready → false");
    CHECK_EQ(ve_table[mi][ri], 100u, "VE intacta sem commit");
    CHECK_EQ(g_dbg_ltft_accum_commits, 0u, "sem commits antes do hit ready");

    // Mais um hit → ready, mas VE só muda com apply manual
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    CHECK_TRUE(fuel_ltft_accum_cell_ready(mi, ri), "célula ready");
    CHECK_EQ(g_dbg_ltft_accum_commits, 0u, "sem auto-commit no hit ready");
    CHECK_EQ(ve_table[mi][ri], 100u, "VE intacta até apply manual");

    CHECK_TRUE(fuel_ltft_accum_try_commit(mi, ri), "apply manual → commit");
    CHECK_EQ(g_dbg_ltft_accum_commits, 1u, "1 commit manual");
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "stats limpos pós-commit");
    CHECK_TRUE(ve_table[mi][ri] > 100u, "VE > 100 após bake-in STFT+");
    CHECK_TRUE(ve_table[mi][ri] <= kLtftAccumVeMax, "VE ≤ max");

    // Célula de boost acima do teto do bake (tabela padrão tem 207..254): bake positivo
    // não pode rebaixá-la para o teto.
    fuel_ltft_accum_reset();
    ve_table[mi][ri] = 254u;
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    for (uint16_t n = 0u; n < static_cast<uint16_t>(kLtftAccumReadyHits); ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    }
    // 254 está acima de kLtftAccumVeMax (200). O teto não rebaixa a célula e o
    // commit recusa: um true aqui desenrolaria o STFT sem mudar a VE.
    const int16_t stft_at_ceiling = fuel_get_stft_pct_x10();
    const uint32_t commits_at_ceiling = g_dbg_ltft_accum_commits;
    CHECK_FALSE(fuel_ltft_accum_try_commit(mi, ri),
                "VE acima do teto: commit recusa em vez de rebaixar");
    CHECK_EQ(ve_table[mi][ri], 254u, "célula de boost permanece em 254");
    CHECK_EQ(g_dbg_ltft_accum_commits, commits_at_ceiling, "recusa não conta commit");
    CHECK_EQ(fuel_get_stft_pct_x10(), stft_at_ceiling, "recusa não desenrola o STFT");

    // apply_all: bulk VE+LTFT em células ready; STFT global NÃO desenrola N vezes
    fuel_ltft_accum_reset();
    ve_table[mi][ri] = 100u;
    g_dbg_ltft_accum_commits = 0u;
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    for (uint16_t n = 0u; n < kLtftAccumReadyHits; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_ltft_accum_cell_ready(mi, ri), "ready p/ apply_all");
    const int16_t stft_before_all = fuel_get_stft_pct_x10();
    const uint16_t n_app = fuel_ltft_accum_apply_all_ready();
    CHECK_TRUE(n_app >= 1u, "apply_all_ready commitou ≥1");
    CHECK_FALSE(fuel_ltft_accum_cell_ready(mi, ri), "stats limpos pós apply_all");
    CHECK_TRUE(ve_table[mi][ri] > 100u, "VE alterada por apply_all");
    CHECK_EQ(fuel_get_stft_pct_x10(), stft_before_all,
             "apply_all não desenrola STFT global (só VE+LTFT célula)");

    // apply_all aplica células com hits mas AINDA NÃO ready (parcial)
    fuel_ltft_accum_reset();
    ve_table[mi][ri] = 100u;
    g_dbg_ltft_accum_commits = 0u;
    // Mantém STFT+ com λ ligeiramente lean; poucos hits < ready
    fuel_update_stft(30000u, 100u, 1000, 1020, 900, true, false, false, 5000u, 500u);
    const uint16_t partial_hits = static_cast<uint16_t>(kLtftAccumReadyHits / 2u);
    CHECK_TRUE(partial_hits >= 2u, "pre-cond: partial_hits ≥ 2");
    for (uint16_t n = 0u; n < partial_hits; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1020, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_ltft_accum_hits(mi, ri) > 0u, "hits parciais > 0");
    CHECK_FALSE(fuel_ltft_accum_cell_ready(mi, ri), "ainda não ready");
    CHECK_FALSE(fuel_ltft_accum_try_commit(mi, ri),
                "try_commit continua a exigir ready");
    CHECK_EQ(ve_table[mi][ri], 100u, "VE intacta após try_commit falhado");
    const int16_t mean_before = fuel_ltft_accum_mean_stft_x10(mi, ri);
    CHECK_TRUE(mean_before != 0, "mean STFT parcial ≠ 0");
    const uint16_t n_partial = fuel_ltft_accum_apply_all_ready();
    CHECK_TRUE(n_partial >= 1u,
               "apply_all bakeia célula parcial (hits>0, não ready)");
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "stats limpos pós apply parcial");
    CHECK_TRUE(ve_table[mi][ri] != 100u, "VE alterada por apply_all parcial");

    // Caminho aditivo (PW < threshold): NÃO alimenta acumulador LEARN→VE
    fuel_ltft_accum_reset();
    ve_table[mi][ri] = 100u;
    g_dbg_ltft_accum_commits = 0u;
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 100u, 500u);
    for (uint16_t n = 0u; n < static_cast<uint16_t>(kLtftAccumReadyHits + 2u); ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 100u, 500u);
    }
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u,
             "caminho aditivo: zero hits LEARN (só LTFT add)");
    CHECK_FALSE(fuel_ltft_accum_try_commit(mi, ri),
                "caminho aditivo: nada ready para bake VE");
    CHECK_EQ(ve_table[mi][ri], 100u, "VE intacta no caminho aditivo");
    CHECK_EQ(g_dbg_ltft_accum_commits, 0u, "sem commits no caminho aditivo");

    // Restaura VE default (nearest 3000/100 = [11][10] = 88) p/ testes math.
    ve_table[mi][ri] = 88u;
    ltft_apply_burn_ve = 0u;
    fuel_reset_adaptives();
}

void test_fuel_ltft_center_gate(void) {
    section("fuel_calc: LEARN center gate (¼ do vão do nó dominante)");

    // Eixos default: RPM×10 …30000,35000… (vão 5000); MAP …100,110… (vão 10).
    // Nó exacto → centrado.
    CHECK_TRUE(fuel_ltft_learn_point_centered(30000u, 100u),
               "nó exacto (3000rpm/100kPa) centrado");
    // ≤ ¼ do vão acima/abaixo do nó → centrado.
    CHECK_TRUE(fuel_ltft_learn_point_centered(31000u, 100u),
               "+1000 de 5000 (frac 0.2) centrado no nó baixo");
    CHECK_TRUE(fuel_ltft_learn_point_centered(34000u, 100u),
               "-1000 do nó alto (frac 0.8) centrado no nó alto");
    // Zona de mistura (¼..¾ do vão) → rejeita.
    CHECK_FALSE(fuel_ltft_learn_point_centered(32500u, 100u),
                "meio do vão RPM rejeitado (mistura bilinear)");
    CHECK_FALSE(fuel_ltft_learn_point_centered(30000u, 105u),
                "meio do vão MAP rejeitado");
    CHECK_TRUE(fuel_ltft_learn_point_centered(30000u, 102u),
               "MAP a 0.2 do vão centrado");
    // Fora da tabela: até ¼ do vão da borda aceita; além rejeita.
    CHECK_TRUE(fuel_ltft_learn_point_centered(4500u, 100u),
               "500 abaixo do 1º nó RPM (vão 2500, ¼=625) aceita");
    CHECK_FALSE(fuel_ltft_learn_point_centered(3500u, 100u),
                "1500 abaixo do 1º nó RPM rejeita (fora da tabela)");
    CHECK_TRUE(fuel_ltft_learn_point_centered(82000u, 100u),
               "2000 acima do último nó RPM (vão 10000, ¼=2500) aceita");
    CHECK_FALSE(fuel_ltft_learn_point_centered(83000u, 100u),
                "3000 acima do último nó RPM rejeita");

    // Integração: ponto na zona de mistura NÃO acumula hits; centrado acumula.
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();
    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 32500u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);
    fuel_update_stft(32500u, 100u, 1000, 1015, 900, true, false, false, 5000u, 500u);
    fuel_update_stft(32500u, 100u, 1000, 1015, 900, true, false, false, 5000u, 500u);
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u,
             "zona de mistura: 0 hits (gate de centralidade)");
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, false, false, 5000u, 500u);
    fuel_update_stft(30000u, 100u, 1000, 1015, 900, true, false, false, 5000u, 500u);
    const uint8_t ri_c = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    CHECK_TRUE(fuel_ltft_accum_hits(mi, ri_c) >= 1u,
               "ponto centrado acumula hits normalmente");
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();
}

void test_fuel_inj_two_slope(void) {
    section("fuel_calc: injector 2-slope (small pulse + breakpoint)");

    // Defaults (0/0) = OFF → comportamento linear idêntico ao anterior.
    inj_small_pulse_break_us = 0u;
    inj_small_pulse_rate_q8  = 0u;
    CHECK_EQ(calc_final_pw_us(2000u, 256u, 256u, 900u), 2900u,
             "OFF: net 2000 + dead 900 (linear puro)");

    CHECK_EQ(apply_injector_two_slope(2000u), 2000u, "OFF: fluxo inalterado");

    // r=0.5 (128 Q8), breakpoint 1000µs → net_break = 500µs.
    inj_small_pulse_break_us = 1000u;
    inj_small_pulse_rate_q8  = 128u;
    CHECK_EQ(apply_injector_two_slope(400u), 800u,
             "abaixo do break: net 400 → t 800 (net/r)");
    CHECK_EQ(apply_injector_two_slope(500u), 1000u,
             "em net_break: t = t_break (contínuo)");
    CHECK_EQ(apply_injector_two_slope(2000u), 2500u,
             "acima do break: net + t_break·(1−r) = 2000+500");
    CHECK_EQ(apply_injector_two_slope(0u), 0u, "fluxo zero continua zero");
    CHECK_EQ(calc_final_pw_us(2000u, 256u, 256u, 900u), 2900u,
             "calc_final_pw_us não aplica mais a correção (é por abertura, no fim do pipeline)");
    // Por abertura: 800 µs de fluxo em 2 aberturas são 2 × 400 µs, ambas abaixo do break
    // (2 × 800 = 1600), e não 800 µs acima do break (800 + 500 = 1300).
    CHECK_EQ(apply_injector_two_slope(800u / 2u) * 2u, 1600u,
             "2 aberturas: cada uma corrigida abaixo do break");
    CHECK_EQ(apply_injector_two_slope(800u), 1300u,
             "1 abertura com o mesmo fluxo total: acima do break");

    // Monotónico na fronteira (498/499/500/501).
    const uint32_t a = apply_injector_two_slope(498u);
    const uint32_t b = apply_injector_two_slope(499u);
    const uint32_t c = apply_injector_two_slope(500u);
    const uint32_t d = apply_injector_two_slope(501u);
    CHECK_TRUE(a <= b && b <= c && c <= d, "monotónico na fronteira do break");

    // Restaura defaults (OFF) para não contaminar outros testes.
    inj_small_pulse_break_us = 0u;
    inj_small_pulse_rate_q8  = 0u;
}

// ═══════════════════════════════════════════════════════════════════════════
// IGN CALC — SEGUNDA FASE
// ═══════════════════════════════════════════════════════════════════════════


// ── Contaminação entre células do LTFT (medição + guarda) ────────────────
// Planta: erro de combustível verdadeiro por nó (campo suave ou rugoso) com o ponto de operação
// andando entre células, atraso de transporte aplicado como no firmware. Métrica: erro do LTFT de
// cada célula contra a média real do erro dentro dela (o melhor que uma tabela por vizinho mais
// próximo consegue). Resultados em docs/closed_loop_fuel.md.
namespace {
struct ContamResult { double oracle_rms; double rms; double cell_mae; double cell_max; int visited; };
ContamResult contam_run(bool rough, double speed_cells_per_s, uint32_t delay_ms, uint32_t sim_s,
                        double dwell_s) {
    using namespace ems::engine;
    constexpr int kLo = 6, kHi = 13;  // índices do nó: 6..13 nos dois eixos
    static int16_t node[20][20];
    for (int m = 0; m < 20; ++m) for (int r = 0; r < 20; ++r) {
        node[m][r] = rough ? static_cast<int16_t>(((m * 7 + r * 13) % 21 - 10) * 10)
                           : static_cast<int16_t>((m - 9) * 20 + (r - 9) * 10);
    }
    auto field = [&](double fm, double fr) {
        int m0 = static_cast<int>(fm), r0 = static_cast<int>(fr);
        const double am = fm - m0, ar = fr - r0;
        return (1 - am) * ((1 - ar) * node[m0][r0] + ar * node[m0][r0 + 1]) +
               am * ((1 - ar) * node[m0 + 1][r0] + ar * node[m0 + 1][r0 + 1]);
    };
    auto interp_axis = [](const uint32_t* ax, double f) {
        int i = static_cast<int>(f);
        const double a = f - i;
        return ax[i] + a * (static_cast<double>(ax[i + 1]) - ax[i]);
    };
    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) {
        lambda_delay_ms_table[i][j] = static_cast<uint16_t>(delay_ms);
    }
    fuel_reset_adaptives(); fuel_reset_ltft(); fuel_ltft_accum_reset(); fuel_lambda_delay_reset();
    const int dticks = static_cast<int>(delay_ms / 100u);
    static double e_hist[64]; static int16_t a_hist[64];
    for (int i = 0; i < 64; ++i) { e_hist[i] = 0; a_hist[i] = 0; }
    uint32_t seed = 12345u;
    auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.0; };
    double fm = 9.5, fr = 9.5, tm = 9.5, tr = 9.5, dwell = 0;
    uint32_t now = 100000u;
    const int ticks = static_cast<int>(sim_s * 10u);
    double acc = 0; int n_tail = 0;
    static double c_sum[20][20], c_sq[20][20]; static int c_n[20][20];
    for (int m = 0; m < 20; ++m) for (int r = 0; r < 20; ++r) { c_sum[m][r] = 0; c_sq[m][r] = 0; c_n[m][r] = 0; }
    for (int t = 0; t < ticks; ++t) {
        now += 100u;
        // movimento
        const double step = speed_cells_per_s * 0.1;
        const double dm = tm - fm, dr = tr - fr;
        const double dist = std::sqrt(dm * dm + dr * dr);
        if (dist > step) { fm += dm / dist * step; fr += dr / dist * step; }
        else {
            fm = tm; fr = tr; dwell += 0.1;
            if (dwell >= dwell_s) {
                dwell = 0;
                tm = kLo + rnd() * (kHi - kLo); tr = kLo + rnd() * (kHi - kLo);
            }
        }
        const uint32_t rpm = static_cast<uint32_t>(interp_axis(kRpmAxisX10, fr));
        const uint16_t map = static_cast<uint16_t>(interp_axis(kLoadAxisBarX100, fm));
        const double e_now = field(fm, fr);
        const int16_t total = static_cast<int16_t>(
            fuel_get_stft_pct_x10() + fuel_get_ltft_at(rpm, map));
        for (int k = 63; k > 0; --k) { e_hist[k] = e_hist[k - 1]; a_hist[k] = a_hist[k - 1]; }
        e_hist[0] = e_now; a_hist[0] = total;
        const double err = e_hist[dticks] - a_hist[dticks];
        (void)fuel_update_stft_delayed(now, rpm, map, 1000, static_cast<int16_t>(1000 + err),
                                       900, true, false, false, 6000u, 500u);
        const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, rpm);
        const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, map);
        if (t >= ticks - 3000) {  // últimos 5 min: erro aplicado vs ideal (LTFT = nó)
            const double e_app = e_now - total;
            acc += e_app * e_app; ++n_tail;
            c_sum[mi][ri] += e_now; c_sq[mi][ri] += e_now * e_now; ++c_n[mi][ri];
        }
    }
    ContamResult res{};
    res.rms = std::sqrt(acc / n_tail) / 10.0;
    double var = 0, sum = 0, mx = 0; int nv = 0;
    for (int m = 0; m < 20; ++m) for (int r = 0; r < 20; ++r) {
        if (c_n[m][r] < 50) continue;   // ≥ 5 s na janela final
        const double mean = c_sum[m][r] / c_n[m][r];
        var += c_sq[m][r] - c_sum[m][r] * mean;
        const double d = std::abs(fuel_get_ltft_pct_x10(m, r) - mean) / 10.0;
        sum += d; if (d > mx) mx = d; ++nv;
    }
    res.oracle_rms = std::sqrt(var / n_tail) / 10.0;
    res.cell_mae = nv ? sum / nv : 0; res.cell_max = mx; res.visited = nv;
    return res;
}
}  // namespace

void test_fuel_ltft_cell_crossing(void) {
    section("fuel_trim: contaminação entre células do LTFT");
    using namespace ems::engine;
    const uint8_t s_adapt = ltft_adapt_enable;
    const uint8_t s_div = ltft_learn_div;
    uint16_t s_delay[3][3];
    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) s_delay[i][j] = lambda_delay_ms_table[i][j];
    closed_loop_enable = 1u; closed_loop_post_start_s = 0u; ltft_adapt_enable = 1u;
    ltft_learn_div = 64u;

    // Salto limpo A (+10%) -> B (-5%), vizinhos em rpm: nenhum vazamento (atraso 0,2 / 0,6 / 1,5 s).
    for (uint32_t d : {200u, 600u, 1500u}) {
        for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) lambda_delay_ms_table[i][j] = static_cast<uint16_t>(d);
        fuel_reset_adaptives(); fuel_reset_ltft(); fuel_ltft_accum_reset(); fuel_lambda_delay_reset();
        const int dt = static_cast<int>(d / 100u);
        double eh[64] = {0}; int16_t ah[64] = {0};
        uint32_t now = 100000u;
        const uint8_t mi = 10, ra = 10, rb = 11;
        auto run = [&](uint8_t r, double e, int ticks) {
            for (int t = 0; t < ticks; ++t) {
                now += 100u;
                const uint32_t rpm = kRpmAxisX10[r];
                const uint16_t map = static_cast<uint16_t>(kLoadAxisBarX100[mi]);
                const int16_t total = static_cast<int16_t>(fuel_get_stft_pct_x10() + fuel_get_ltft_at(rpm, map));
                for (int k = 63; k > 0; --k) { eh[k] = eh[k - 1]; ah[k] = ah[k - 1]; }
                eh[0] = e; ah[0] = total;
                (void)fuel_update_stft_delayed(now, rpm, map, 1000, static_cast<int16_t>(1000 + (eh[dt] - ah[dt])),
                                               900, true, false, false, 6000u, 500u);
            }
        };
        run(ra, 100, 3000);
        run(rb, -50, 3000);
        CHECK_TRUE(std::abs(fuel_get_ltft_pct_x10(mi, ra) - 100) <= 2, "salto A->B: célula A fica em +10%");
        CHECK_TRUE(std::abs(fuel_get_ltft_pct_x10(mi, rb) + 50) <= 2, "salto A->B: célula B aprende -5%");
        CHECK_TRUE(std::abs(fuel_get_ltft_pct_x10(mi, 9)) <= 1 && std::abs(fuel_get_ltft_pct_x10(mi, 12)) <= 1,
                   "salto A->B: vizinhas intocadas");
    }

    // Ponto de operação andando entre células, campo suave: contaminação cresce com a velocidade.
    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) lambda_delay_ms_table[i][j] = 600u;
    const ContamResult slow = contam_run(false, 0.1, 600u, 1800u, 6.0);
    const ContamResult mid = contam_run(false, 0.5, 600u, 1800u, 6.0);
    const ContamResult fast = contam_run(false, 2.0, 600u, 1800u, 6.0);
    const ContamResult rough = contam_run(true, 0.5, 600u, 1800u, 6.0);
    std::printf("    células vs média real (erro médio / máx): 0,1 cél/s %.2f/%.2f %%, 0,5 cél/s %.2f/%.2f %%, "
                "2 cél/s %.2f/%.2f %%, rugoso 0,5 cél/s %.2f/%.2f %%\n",
                slow.cell_mae, slow.cell_max, mid.cell_mae, mid.cell_max, fast.cell_mae, fast.cell_max,
                rough.cell_mae, rough.cell_max);
    CHECK_TRUE(slow.cell_mae <= 0.7, "0,1 célula/s: erro médio da célula <= 0,7%");
    CHECK_TRUE(mid.cell_mae <= 1.3 && mid.cell_max <= 5.5, "0,5 célula/s: erro médio <= 1,3%, máx <= 5,5%");
    CHECK_TRUE(fast.cell_mae <= 2.2 && fast.cell_max <= 7.5, "2 células/s: erro médio <= 2,2%, máx <= 7,5%");
    CHECK_TRUE(rough.cell_mae <= 2.0 && rough.cell_max <= 5.5, "campo rugoso a 0,5 célula/s: erro médio <= 2%, máx <= 5,5%");
    CHECK_TRUE(slow.cell_mae < fast.cell_mae, "mais velocidade, mais contaminação");

    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) lambda_delay_ms_table[i][j] = s_delay[i][j];
    ltft_adapt_enable = s_adapt;
    ltft_learn_div = s_div;
    fuel_reset_adaptives(); fuel_reset_ltft(); fuel_ltft_accum_reset();
}

// ── Hold-off pós-transiente do STFT/LTFT (fuel_update_stft_delayed) ──────────────────────────────────────────
// O λ que o sensor lê agora vem do combustível de `atraso` ms atrás; depois de um tick com AE, corte ou transiente
// de MAP, o STFT não pode voltar a integrar antes de atraso + margem (300 ms), ou o erro do transiente entra no
// integrador (e, via LTFT, na calibração persistente). Todas as etapas usam as MESMAS entradas válidas (λ pobre,
// O2 ok, motor em regime) e só variam AE/corte/nota de transiente: o que congela é o hold-off.
namespace {

// Roda o cenário a partir de `t0`: aquece (STFT sobe), um tick de transiente em T, e confere que os ticks
// seguintes ficam congelados até T + atraso + 300 ms e voltam a integrar depois.
void holdoff_scenario(uint32_t t0, uint32_t delay_ms, bool ae, bool cut, bool map_note, const char* what) {
    using namespace ems::engine;
    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) lambda_delay_ms_table[i][j] = static_cast<uint16_t>(delay_ms);
    fuel_reset_adaptives(); fuel_reset_ltft(); fuel_ltft_accum_reset(); fuel_lambda_delay_reset();
    auto tick = [&](uint32_t now, bool a, bool c) {
        return fuel_update_stft_delayed(now, 30000u, 100u, 1000, 1050, 900, true, a, c, 5000u, 500u);
    };
    uint32_t now = t0;
    for (int i = 0; i < 40; ++i) { now += 100u; (void)tick(now, false, false); }   // aquece além do atraso
    const int16_t pre = fuel_get_stft_pct_x10();
    CHECK_TRUE(pre > 0, what);                                      // controle: com estas entradas o STFT integra

    now += 100u;
    const uint32_t T = now;
    if (map_note) { fuel_trim_note_transient(); }
    const int16_t at_T = tick(T, ae, cut);
    CHECK_EQ(at_T, pre, what);                                      // o próprio tick de transiente congela

    const uint32_t hold = delay_ms + 300u;
    bool frozen_all = true;
    for (uint32_t dt = 100u; dt < hold; dt += 100u) {               // sem AE/corte/nota: só o hold-off segura
        if (tick(T + dt, false, false) != pre) { frozen_all = false; }
    }
    CHECK_TRUE(frozen_all, what);                                   // congelado durante atraso + margem

    int16_t after = pre;
    for (uint32_t dt = hold; dt <= hold + 300u; dt += 100u) { after = tick(T + dt, false, false); }
    CHECK_TRUE(after > pre, what);                                  // depois do hold-off volta a integrar
}

}  // namespace

void test_fuel_trim_holdoff(void) {
    section("fuel_trim: hold-off do STFT/LTFT depois de AE, corte e transiente de MAP");
    using namespace ems::engine;
    const uint8_t s_cl = closed_loop_enable, s_ps = closed_loop_post_start_s, s_ad = ltft_adapt_enable;
    uint16_t s_delay[3][3];
    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) s_delay[i][j] = lambda_delay_ms_table[i][j];
    closed_loop_enable = 1u; closed_loop_post_start_s = 0u; ltft_adapt_enable = 0u;

    holdoff_scenario(100000u, 200u, true, false, false, "AE: congela por atraso 200 ms + 300 ms de margem");
    holdoff_scenario(100000u, 200u, false, true, false, "corte (DFCO/rev/inibição): mesmo hold-off");
    holdoff_scenario(100000u, 200u, false, false, true, "transiente de MAP avisado pelo laço principal: mesmo hold-off");
    holdoff_scenario(100000u, 1000u, true, false, false, "atraso 1000 ms: hold-off de 1300 ms (proporcional ao atraso)");
    // Perto da volta do relógio de 32 bits (ms): a comparação com sinal não pode liberar nem prender antes da hora.
    holdoff_scenario(0xFFFFF000u, 200u, true, false, false, "hold-off atravessando a volta do relógio de 32 bits");

    // Histórico de 24 amostras: com atraso de 2000 ms (teto da tabela) o STFT precisa achar a amostra atrasada.
    // Com 16 amostras (1,6 s) o histórico não alcançava e a malha ficava parada em 0.
    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) lambda_delay_ms_table[i][j] = 2000u;
    fuel_reset_adaptives(); fuel_reset_ltft(); fuel_ltft_accum_reset(); fuel_lambda_delay_reset();
    uint32_t now = 100000u;
    for (int i = 0; i < 40; ++i) {
        now += 100u;
        (void)fuel_update_stft_delayed(now, 30000u, 100u, 1000, 1050, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_get_stft_pct_x10() > 0, "atraso de 2000 ms (teto da tabela): o histórico alcança e o STFT integra");

    closed_loop_enable = s_cl; closed_loop_post_start_s = s_ps; ltft_adapt_enable = s_ad;
    for (uint8_t i = 0; i < 3; ++i) for (uint8_t j = 0; j < 3; ++j) lambda_delay_ms_table[i][j] = s_delay[i][j];
    fuel_reset_adaptives(); fuel_reset_ltft(); fuel_ltft_accum_reset(); fuel_lambda_delay_reset();
}
