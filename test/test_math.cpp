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
extern volatile uint32_t ems_test_cam_gpio_idr;

using namespace ems::drv;
using namespace ems::engine;
using namespace ems::app;
using namespace ems::hal;

void test_math_req_fuel(void) {
    // calc_req_fuel_us formula:
    //   num = displacement_cc × kAirDensityMgPerCcX1000(1184) × 100 × 60000000
    //   den = cylinders × stoich_afr_x100 × injector_flow_cc_min × kFuelDensityMgPerCc(755) × 1000
    //   result = num / den (integer)
    //
    // Derivado independentemente em Python:
    //   num = 1998×1184×100×60000000 = 14193792000000000
    //   den = 4×1470×440×755×1000   = 1953336000000
    //   result = 7266 µs
    section("MATH: calc_req_fuel_us formula exacta");
    CHECK_EQ(calc_req_fuel_us(1998u, 4u, 440u, 1470u), 7266u,
             "req_fuel(1998cc,4cyl,440cc/min,AFR14.7) = 7266µs");

    // Caso de proporcionalidade: deslocamento ÷ 2 → req_fuel ÷ 2
    // calc_req_fuel_us(999,4,440,1470) = 7266/2... mas integer, verificamos proporcionalidade
    const uint32_t req_half = calc_req_fuel_us(999u, 4u, 440u, 1470u);
    CHECK_TRUE(req_half >= 3630u && req_half <= 3634u,
               "half displacement → approx half req_fuel (3632±2)");

    // Injetor 2× mais caudal → req_fuel ÷ 2
    const uint32_t req_big_inj = calc_req_fuel_us(1998u, 4u, 880u, 1470u);
    CHECK_TRUE(req_big_inj >= 3630u && req_big_inj <= 3634u,
               "2× injector flow → approx half req_fuel (3633±2)");

    // Guards: zero inputs
    CHECK_EQ(calc_req_fuel_us(0u, 4u, 440u, 1470u), 0u, "displacement=0 → 0");
    CHECK_EQ(calc_req_fuel_us(1998u, 0u, 440u, 1470u), 0u, "cylinders=0 → 0");
}

void test_math_table3d_bilinear(void) {
    using namespace ems::engine;
    section("MATH: table3d bilinear interpolation 2D (fx>0, fy>0)");

    // Ponto: x=6250, y=25.
    // kRpmAxisX10:        [0]=5000, [1]=7500  → xi=0, fx=(6250-5000)×256/2500=128
    // kLoadAxisBarX100:   [0]=20,   [1]=30    → yi=0, fy=(25-20)×256/10=128
    //
    // Tabela (só as 4 células que importam, resto=0):
    //   [yi][xi]=[0][0]=10  [0][1]=20
    //   [1][0]=30           [1][1]=40
    //
    // Cálculo:
    //   v0 = lerp(10,20,128) = 10 + 10×128/256 = 15
    //   v1 = lerp(30,40,128) = 30 + 10×128/256 = 35
    //   v  = lerp(15,35,128) = 15 + 20×128/256 = 25
    static uint8_t tbl_u8[kTableAxisSize][kTableAxisSize] = {};
    tbl_u8[0][0] = 10u; tbl_u8[0][1] = 20u;
    tbl_u8[1][0] = 30u; tbl_u8[1][1] = 40u;

    const Table2dLookup lk_mid = table3d_prepare_lookup(
        kRpmAxisX10, kLoadAxisBarX100, 6250u, 25u);
    CHECK_EQ(lk_mid.fx_q8, 128u, "fx=128 at x=6250 (midpoint axis[0]=5000..axis[1]=7500)");
    CHECK_EQ(lk_mid.fy_q8, 128u, "fy=128 at y=25 (midpoint axis[0]=20..axis[1]=30)");

    const uint8_t result = table3d_lookup_u8_prepared(tbl_u8, lk_mid);
    CHECK_EQ(result, 25u, "bilinear([10,20/30,40],fx=fy=128) = 25");

    // Verifica é realmente 2D: alterar apenas fy modifica o resultado
    const Table2dLookup lk_bottom = table3d_prepare_lookup(
        kRpmAxisX10, kLoadAxisBarX100, 6250u, 20u);  // fy=0 (linha inferior)
    const uint8_t result_bottom = table3d_lookup_u8_prepared(tbl_u8, lk_bottom);
    CHECK_EQ(result_bottom, 15u,
             "bilinear com fy=0: lerp(10,20,128)=15 (só linha yi=0)");

    const Table2dLookup lk_top = table3d_prepare_lookup(
        kRpmAxisX10, kLoadAxisBarX100, 6250u, 30u);  // fy=255 (linha superior)
    const uint8_t result_top = table3d_lookup_u8_prepared(tbl_u8, lk_top);
    CHECK_EQ(result_top, 35u,
             "bilinear com fy=255: lerp(30,40,128)=35 (linha yi=1 por frac=255)");

    // Caso i8 com valores negativos: [0][0]=-20,[0][1]=0,[1][0]=0,[1][1]=20
    // v0=lerp(-20,0,128)=-10, v1=lerp(0,20,128)=10, v=lerp(-10,10,128)=0
    static int8_t tbl_i8[kTableAxisSize][kTableAxisSize] = {};
    tbl_i8[0][0] = -20; tbl_i8[0][1] = 0;
    tbl_i8[1][0] =   0; tbl_i8[1][1] = 20;
    const int16_t result_i8 = table3d_lookup_i8_prepared(tbl_i8, lk_mid);
    CHECK_EQ(result_i8, 0, "bilinear i8([-20,0/0,20],fx=fy=128) = 0 (centro)");

    section("MATH: table3d frac=255 boundary (lerp retorna valor exato de b)");
    // Sem o caso especial frac=255, lerp(0,100,255)=99; com ele retorna 100.
    static uint8_t tbl_bound[kTableAxisSize][kTableAxisSize] = {};
    tbl_bound[0][0] =   0u;
    tbl_bound[0][1] = 100u;  // xi+1, yi=0
    // x=7485 → frac=(7485-5000)×256/2500=2485×256/2500=254 → lerp(0,100,254)=99
    const Table2dLookup lk_254 = table3d_prepare_lookup(
        kRpmAxisX10, kLoadAxisBarX100, 7485u, 20u);
    CHECK_EQ(lk_254.fx_q8, 254u, "x=7485 → frac=254 (abaixo do caso especial)");
    const uint8_t r254 = table3d_lookup_u8_prepared(tbl_bound, lk_254);
    CHECK_EQ(r254, 99u, "lerp(0,100,254)=99 (truncamento normal)");

    // x=7500 → frac=255 → caso especial retorna b=100 (não 99)
    const Table2dLookup lk_255 = table3d_prepare_lookup(
        kRpmAxisX10, kLoadAxisBarX100, 7500u, 20u);
    CHECK_EQ(lk_255.fx_q8, 255u, "x=7500=axis[1] → frac=255 (caso especial)");
    const uint8_t r255 = table3d_lookup_u8_prepared(tbl_bound, lk_255);
    CHECK_EQ(r255, 100u, "lerp(0,100,255)=100 (caso especial frac=255 retorna b exato)");
}

void test_math_corrections(void) {
    section("MATH: corr_clt valores exactos (interp linear em tabela)");
    // clt_corr_axis_x10 = {-400,-100,0,200,...}
    // clt_corr_x256     = {384, 352,320,288,...}
    // Ponto -250 (midpoint entre -400 e -100):
    //   frac = (-250-(-400))×256/(-100-(-400)) = 150×256/300 = 128
    //   lerp(384,352,128) = 384 + (352-384)×128/256 = 384-16 = 368
    CHECK_EQ(corr_clt(-250), 368u, "corr_clt(-250) = 368 (interp exacta)");

    // Ponto extremo inferior: usa clt_corr_x256[0]=384
    CHECK_EQ(corr_clt(-400), 384u, "corr_clt(-400) = 384 (valor eixo 0)");

    section("MATH: corr_iat valores exactos");
    // iat_corr_axis_x10 = {-200,0,200,400,600,800,1000,1200}
    // iat_corr_x256     = {256, 256,256,256,256,266, 276, 288}
    // (margem de proteção apenas, não compensação de densidade — ver
    // corr_iat_density_q8 para a parte física. Placeholder não calibrado:
    // neutro até 40°C, subida modesta acima disso.)
    // Ponto 100 (midpoint 0..200, ambos os nós valem 256):
    CHECK_EQ(corr_iat(100), 256u, "corr_iat(100) = 256 (ambos os nós neutros)");
    CHECK_EQ(corr_iat(200), 256u, "corr_iat(200) = 256 (valor ref, frac=255→b)");

    section("MATH: corr_vbatt valores exactos (dead-time do injector)");
    // vbatt_corr_axis_mv  = {9000,...,12000,13000,...}
    // injector_dead_time  = {1400,..., 900,  800,...}
    // Ponto 12500 (midpoint 12000..13000):
    //   frac = 500×256/1000 = 128
    //   lerp(900,800,128) = 900 + (800-900)×128/256 = 900-50 = 850
    CHECK_EQ(corr_vbatt(12500u), 850u, "corr_vbatt(12500mV) = 850µs (interp exacta)");

    // Monotonícidade: vbatt mais baixo → dead-time maior
    CHECK_TRUE(corr_vbatt(9000u) > corr_vbatt(16000u),
               "dead-time monotonicamente decrescente com vbatt");
    CHECK_TRUE(corr_vbatt(11000u) > corr_vbatt(13000u),
               "dead-time(11V) > dead-time(13V)");
}

void test_math_stft_gains(void) {
    section("MATH: fuel_update_stft ganhos Kp e Ki exactos");
    // STFT isolado: com o LTFT ligado ele drena o integrador (transferência sem salto).
    const uint8_t s_adapt = ems::engine::ltft_adapt_enable;
    ems::engine::ltft_adapt_enable = 0u;
    // Kp = kStftKpNum/100 = 3/100. Por error=200 x1000: p = 200×3/100 = 6 x10
    // Ki = 10/1000 (padrão). Por error=200 x1000: i += 200×10/1000 = 2 x10
    // Após N chamadas com erro constante de 200 x1000 (20% lean):
    //   integrator = 2N (sem clamp), stft = 6 + 2N
    // Verificar após 1 chamada: stft=8; após 10: stft=26; após 300: stft=250 (clampado)

    fuel_reset_adaptives();
    // 1 chamada: p=6, integrator=2, stft=8
    const int16_t s1 = fuel_update_stft(
        30000u, 100u, 1000, 1200, 900, true, false, false, 30000u, 500u);
    CHECK_EQ(s1, 8, "STFT após 1 call (lean 20%): p=6 + I=2 = 8");

    // Após 9 calls adicionais (total 10): integrator=20, stft=26
    for (int i = 0; i < 9; ++i) {
        fuel_update_stft(30000u, 100u, 1000, 1200, 900, true, false, false, 30000u, 500u);
    }
    CHECK_EQ(fuel_get_stft_pct_x10(), 26, "STFT após 10 calls: p=6 + I=20 = 26");

    section("MATH: fuel_update_stft clamp kStftClampX10=250");
    // Após 300 chamadas: integrator clamped=250, stft=clamp(6+250,-250,250)=250
    for (int i = 0; i < 290; ++i) {
        fuel_update_stft(30000u, 100u, 1000, 1200, 900, true, false, false, 30000u, 500u);
    }
    CHECK_EQ(fuel_get_stft_pct_x10(), 250, "STFT saturado no clamp kStftClampX10=250");

    section("MATH: STFT congela abaixo de 40°C e corrige a 60°C");
    // kClosedLoopMinCltX10 = 400. 390 (39.0°C) está fechado. 600 (60.0°C) está
    // aberto. O erro é rico (λ 0.800 vs alvo 1.000): se o loop estiver aberto
    // o trim saturado em 250 desce. No frio tem de ficar.
    const int16_t s_cold = fuel_update_stft(
        30000u, 100u, 1000, 800, 390, true, false, false, 30000u, 500u);
    CHECK_EQ(s_cold, 250, "CLT 39°C: STFT congelado em 250");
    const int16_t s_warm = fuel_update_stft(
        30000u, 100u, 1000, 800, 600, true, false, false, 30000u, 500u);
    CHECK_TRUE(s_warm < 250, "CLT 60°C: closed loop aberto, erro rico desce o STFT");

    section("MATH: fuel_update_stft termo P não trunca a zero em erro pequeno");
    // error=33 x1000 (3,3% lean) está na faixa normal de operação — antes do
    // fix, p_x10=(33×3)/100=0 (trunca) E integrator/100=floor(16/100)=0, então
    // a 1ª chamada não aplicava NENHUMA correção apesar do erro real. Com o
    // fix, p e integrator somam-se em ×1000 antes de dividir por 100 uma
    // única vez: (33×3 + floor(33×5/10)) / 100 = (99+16)/100 = 1.
    fuel_reset_adaptives();
    const int16_t s_small_err = fuel_update_stft(
        30000u, 100u, 1000, 1033, 900, true, false, false, 30000u, 500u);
    CHECK_EQ(s_small_err, 1,
             "erro pequeno (3,3%) já corrige após 1 chamada — P não é perdido no truncamento");
    ems::engine::ltft_adapt_enable = s_adapt;
}

void test_math_inj_scheduler_ticks(void) {
    section("MATH: inj_pw_us_to_scheduler_ticks (TIM5 62.5 MHz, 16 ns/tick)");
    using namespace ems::engine;
    // Same formula on host and target: 1 µs = 62.5 ticks.
    CHECK_EQ(inj_pw_us_to_scheduler_ticks(1000u), 62500u,
             "1000µs = 62500 ticks");
    CHECK_EQ(inj_pw_us_to_scheduler_ticks(101u), 6312u,
             "101µs = 6312.5 → 6312 ticks (floor)");
    CHECK_EQ(inj_pw_us_to_scheduler_ticks(0u), 0u,
             "0µs → 0 ticks");
    // Proporcionalidade: dobrar PW dobra ticks
    CHECK_EQ(inj_pw_us_to_scheduler_ticks(2000u), 2u * inj_pw_us_to_scheduler_ticks(1000u),
             "proporcionalidade linear");
}

void test_math_xtau_convergence(void) {
    using namespace ems::engine;
    constexpr uint32_t kRpm = 30000u;   // 3000 rpm
    constexpr uint16_t kMap = 145u;

    section("MATH: transient_fuel_xtau steady-state injected = desired");
    // Prova analítica: em regime permanente
    //   injected = (desired - wall/tau) × 256/(256-x)
    //   wall/tau = injected × x/256 (depósito == evaporação por ciclo)
    //   => injected = desired
    // Produção chama o modelo a cada 2 ms; o filme avança dt/ciclo por chamada.
    // @ clt=800, 3000 rpm: x_q8≈32, τ≈11 ciclos (440 ms) → 12000 chamadas (24 s) >> 5τ.
    xtau_autocalib_reset();
    transient_fuel_reset();
    uint32_t out = 0u;
    for (int i = 0; i < 12000; ++i) {
        out = transient_fuel_xtau_with_autocalib(5000u, kRpm, kMap, 800, true, 2u);
    }
    // Tolera ±25µs (0,5%) por truncamento Q8 (wall_q8 em aritmética inteira)
    CHECK_TRUE(out >= 4975u && out <= 5025u,
               "xtau steady-state: injected ≈ desired=5000 (±0,5%)");

    section("MATH: transient_fuel_xtau transitorio — overshot no arranque (wall=0)");
    // Com wall=0 na chamada inicial: evap=0, numerator=desired,
    // injected = desired × 256/(256-x_q8). Com x_q8≈32: 5000×256/224 ≈ 5714µs.
    xtau_autocalib_reset();
    transient_fuel_reset();
    const uint32_t first_out =
        transient_fuel_xtau_with_autocalib(5000u, kRpm, kMap, 800, true, 2u);
    // first_out deve ser > desired (wall vazia → injetor compensa parede)
    CHECK_TRUE(first_out > 5000u,
               "xtau arranque: 1ª injecao > desired (parede vazia → overshot)");
    // E inferior ao limite de clamp (100ms)
    CHECK_TRUE(first_out <= 100000u, "xtau 1ª injeção ≤ 100ms clamp");
}

// Regime e degrau no ritmo de produção (2 ms), em três temperaturas e em outra cadência.
void test_math_xtau_steady_and_step(void) {
    using namespace ems::engine;
    constexpr uint32_t kDesired = 11801u;
    constexpr uint32_t kRpm = 30000u;
    constexpr uint16_t kMap = 145u;
    const uint32_t tol = kDesired / 200u;  // ±0,5%

    section("MATH: xtau — regime permanente devolve o pedido (dt = 2 ms)");
    const int16_t clts[] = {-100, 200, 886};
    const char* names[] = {"CLT −10 °C: injetado == pedido", "CLT 20 °C: injetado == pedido",
                           "CLT 88,6 °C: injetado == pedido"};
    for (int k = 0; k < 3; ++k) {
        xtau_autocalib_reset();
        transient_fuel_reset();
        uint32_t o = 0u;
        for (int i = 0; i < 12000; ++i) {  // 24 s
            o = transient_fuel_xtau_with_autocalib(kDesired, kRpm, kMap, clts[k], true, 2u);
        }
        CHECK_TRUE(o + tol >= kDesired && o <= kDesired + tol, names[k]);
    }

    section("MATH: xtau — regime não depende da cadência de chamada");
    xtau_autocalib_reset();
    transient_fuel_reset();
    uint32_t o20 = 0u;
    for (int i = 0; i < 1500; ++i) {
        o20 = transient_fuel_xtau_with_autocalib(kDesired, kRpm, kMap, 886, true, 20u);
    }
    CHECK_TRUE(o20 + tol >= kDesired && o20 <= kDesired + tol, "dt = 20 ms: injetado == pedido");

    section("MATH: xtau — degrau de pedido: sobrecarga inicial e decaimento ao pedido");
    xtau_autocalib_reset();
    transient_fuel_reset();
    for (int i = 0; i < 12000; ++i) {
        transient_fuel_xtau_with_autocalib(kDesired, kRpm, kMap, 886, true, 2u);
    }
    const uint32_t first = transient_fuel_xtau_with_autocalib(20000u, kRpm, kMap, 886, true, 2u);
    CHECK_TRUE(first > 20000u, "tip-in: 1ª saída > pedido (parede absorve parte)");
    CHECK_TRUE(first < 24000u, "tip-in: sobrecarga limitada (não é um ganho estático alto)");
    uint32_t prev = first, at_100ms = 0u, last = first;
    bool monotone = true;
    for (int i = 1; i <= 1500; ++i) {  // 3 s
        last = transient_fuel_xtau_with_autocalib(20000u, kRpm, kMap, 886, true, 2u);
        if (last > prev + 1u) { monotone = false; }
        prev = last;
        if (i == 50) { at_100ms = last; }
    }
    CHECK_TRUE(monotone, "decaimento monotônico ao pedido");
    CHECK_TRUE(at_100ms < first, "a sobrecarga já cai em 100 ms (há dinâmica)");
    CHECK_TRUE(last >= 19900u && last <= 20100u, "após 3 s a saída == pedido (±0,5%)");
}

void test_math_production_tables(void) {
    using namespace ems::engine;
    section("MATH: get_ve / get_lambda / get_advance com tabelas reais");
    // Ponto (3000 RPM = rpm_x10=30000, MAP=100 kPa = map_bar_x100=100).
    // Eixos 20×20: kRpmAxisX10[10]=30000 → floor idx=9, frac=255
    //              kLoadAxisBarX100[11]=100 → floor idx=10, frac=255
    // Frac=255 → lerp devolve o canto alto exacto: ve_table[11][10]=88.
    CHECK_EQ(get_ve(30000u, 100u), 88u,
             "get_ve(3000RPM,100kPa) = 88 (tabela real, frac=255 ambos eixos)");

    // Prepared == direct para mesmo ponto
    const Table2dLookup lk = table3d_prepare_lookup(
        kRpmAxisX10, kLoadAxisBarX100, 30000u, 100u);
    CHECK_EQ(get_ve_prepared(lk), 88u, "get_ve_prepared == 88");

    // lambda_target_table[6]=all 1000; [7]=all 990
    //   v0=lerp(1000,1000,255)=1000; v1=lerp(990,990,255)=990; v=lerp(1000,990,255)=990
    CHECK_EQ(get_lambda_target_x1000(30000u, 100u), 990u,
             "get_lambda(3000RPM,100kPa) = 990 (tabela real)");
    CHECK_EQ(get_lambda_target_x1000_prepared(lk), 990u,
             "get_lambda_prepared == 990");

    // spark_table[6][6]=19,[6][7]=18,[7][6]=17,[7][7]=16
    //   v0=lerp(19,18,255)=18; v1=lerp(17,16,255)=16; v=lerp(18,16,255)=16
    CHECK_EQ(get_advance_x10(30000u, 100u), 160,
             "get_advance_x10(3000RPM,100kPa) = 16.0\u00b0 (tabela real)");
    CHECK_EQ(get_advance_x10_prepared(lk), 160,
             "get_advance_x10_prepared == 160");

    section("MATH: dwell_ms_x10_from_vbatt valor exacto");
    // dwell_vbatt_axis_mv={9000,...,12000,...},dwell_ms_x10={42,...,30,...}
    // 12000 = axis[3]: idx=2, frac=255 → lerp(35,30,255)=30
    CHECK_EQ(dwell_ms_x10_from_vbatt(12000u), 30u,
             "dwell @ 12V = 30 x10 (3.0ms, valor exacto da tabela)");
    CHECK_EQ(dwell_ms_x10_from_vbatt(9000u),  42u,
             "dwell @ 9V = 42 x10 (4.2ms, limite inferior)");

    section("MATH: dwell_ms_x10_from_vbatt_rpm correc\u00e7\u00e3o por RPM");
    // dwell_rpm_axis_rpm={500,1200,4000,7000}, factor_q8={384,288,256,200}
    // rpm_x10=5000 → RPM=500 = axis[0]: frac=0 (value<=axis[0]) → factor=384
    // dwell_final = 30 \u00d7 384 / 256 = 45
    CHECK_EQ(dwell_ms_x10_from_vbatt_rpm(12000u, 5000u), 45u,
             "dwell @ 12V, 500 RPM = 45 x10 (1.5\u00d7 factor de arranque)");
    // rpm_x10=70000 → RPM=7000 = axis[3]: frac=255 → factor=200
    // dwell_final = 30 \u00d7 200 / 256 = 23 (integer: 6000/256=23)
    CHECK_EQ(dwell_ms_x10_from_vbatt_rpm(12000u, 70000u), 23u,
             "dwell @ 12V, 7000 RPM = 23 x10 (0.78\u00d7 factor alto RPM)");

    section("MATH: calc_ae_pw_from_tpsdot formula exacta");
    // Force legacy-style axis for closed-form check (defaults are 30/80/200/500).
    const uint16_t saved_axis[4] = {
        ae_tpsdot_axis_x10[0], ae_tpsdot_axis_x10[1],
        ae_tpsdot_axis_x10[2], ae_tpsdot_axis_x10[3]};
    const uint16_t saved_add[4] = {
        ae_pw_adder_us[0], ae_pw_adder_us[1],
        ae_pw_adder_us[2], ae_pw_adder_us[3]};
    ae_tpsdot_axis_x10[0] = 5u;  ae_tpsdot_axis_x10[1] = 20u;
    ae_tpsdot_axis_x10[2] = 50u; ae_tpsdot_axis_x10[3] = 100u;
    ae_pw_adder_us[0] = 300u; ae_pw_adder_us[1] = 800u;
    ae_pw_adder_us[2] = 1500u; ae_pw_adder_us[3] = 2500u;
    // tpsdot_x10=30 (%/s×10) on axis {5,20,50,100}: between 20 and 50
    //   frac = (30-20)×256/(50-20) = 85
    //   base_pw = lerp(800,1500,85) = 1032
    // clt=800 → bucket 5 → ae_clt_sens[5]=6 → 1032×6/8 = 774
    fuel_reset_adaptives();
    ae_tpsdot_threshold_x10 = 10u;
    CHECK_EQ(calc_ae_pw_from_tpsdot(30, 800), 774,
             "calc_ae_pw_from_tpsdot(30,clt=800): 1032×6/8=774µs");
    // DE: same magnitude / 2, negative
    fuel_reset_adaptives();
    ae_tpsdot_threshold_x10 = 10u;
    CHECK_EQ(calc_ae_pw_from_tpsdot(static_cast<int16_t>(-30), 800), -387,
             "DE tip-out: −(774/2)=−387µs");
    for (int i = 0; i < 4; ++i) {
        ae_tpsdot_axis_x10[i] = saved_axis[i];
        ae_pw_adder_us[i] = saved_add[i];
    }
}

void test_math_misfire_threshold(void) {
    using namespace ems::engine;
    section("MATH: misfire threshold kMisfireThresholdQ8=287 (=1.12×256)");
    // Threshold de detecção: power_sum > (predicted_sum × 287) >> 8
    // = predicted_sum × 1.12109...
    //
    // Com kMisfireWindowTeeth=10, kNormalPeriod=10000 ticks, 16ns/tick:
    //   normal_ns      = 160000
    //   predicted_sum  = 10 × 160000 = 1600000
    //   threshold      = (1600000 × 287) >> 8 = 1793750
    //
    //   1.2× slow: power_sum = 10×192000 = 1920000 > 1793750 → misfire
    //   1.1× slow: power_sum = 10×176000 = 1760000 < 1793750 → NO misfire

    misfire_init();
    misfire_reset();
    // SPK-2: misfire_on_tooth agora também inibe pela máscara de injeção. Limpa o
    // estado do scheduler (máscaras de corte deixadas por testes anteriores) para
    // isolar o teste de threshold.
    ecu_sched_test_reset();

    const uint32_t normal_ns = kNormalPeriod * 16u;   // 160000 ns
    const uint32_t slow_1_2  = static_cast<uint32_t>(normal_ns * 12u / 10u);  // 192000 ns
    const uint32_t slow_1_1  = static_cast<uint32_t>(normal_ns * 11u / 10u);  // 176000 ns

    // Snap para cyl0: phase_A=true, tooth_index 0..9
    // g_tooth_to_cyl[0][0..kMisfireWindowTeeth-1] = cyl0 (mapa preenchido por misfire_init)
    auto feed_window = [&](uint32_t period_ns, uint32_t pred_ns) {
        ems::drv::CkpSnapshot sn{};
        sn.state                    = ems::drv::SyncState::FULL_SYNC;
        sn.phase_A                  = true;
        sn.tooth_period_ns          = period_ns;
        sn.predicted_tooth_period_ns = pred_ns;
        for (uint8_t t = 0u; t < kMisfireWindowTeeth; ++t) {
            sn.tooth_index = t;
            ems::drv::misfire_on_tooth(sn);
        }
    };

    // Alimentar 3 janelas lentas (1.2×) → kMisfireDebounceCycles=3 → evento confirmado
    for (uint8_t w = 0u; w < kMisfireDebounceCycles; ++w) {
        feed_window(slow_1_2, normal_ns);
    }
    CHECK_TRUE(misfire_get_event_count(0u) >= 1u,
               "misfire detectado: 1.2× (power=1920000 > threshold=1793750)");

    misfire_reset();
    // 1.1× slow: power_sum=1760000 < threshold=1793750 → NÃO deve detectar
    for (uint8_t w = 0u; w < kMisfireDebounceCycles; ++w) {
        feed_window(slow_1_1, normal_ns);
    }
    CHECK_EQ(misfire_get_event_count(0u), 0u,
             "sem misfire: 1.1× (power=1760000 < threshold=1793750)");

    section("MATH: misfire threshold sensitivity — proporcionalidade");
    // Verificar que o threshold é exactamente (predicted × 287) >> 8
    // ao calcular a janela mínima de detecção manualmente:
    //   threshold = (1600000 × 287) >> 8 = 459200000 >> 8 = 1793750
    //   min_power_per_tooth = 1793750/10 = 179375 ns (per tooth)
    //   min_period_factor = 179375 / 160000 = 1.1210... (= 287/256)
    const uint32_t threshold_check = (static_cast<uint64_t>(kMisfireWindowTeeth) *
                                       normal_ns * kMisfireThresholdQ8) >> 8u;
    CHECK_EQ(threshold_check, 1793750u, "threshold = predicted_sum × 287/256 = 1793750");
}

void test_math_misfire_fuel_cut_inhibit(void) {
    using namespace ems::engine;
    section("MATH (SPK-2): corte fuel-only inibe misfire (sem falso positivo)");
    misfire_init();
    misfire_reset();
    ecu_sched_test_reset();
    const uint32_t normal_ns = kNormalPeriod * 16u;
    const uint32_t slow_1_2  = static_cast<uint32_t>(normal_ns * 12u / 10u);
    auto feed = [&](uint32_t period_ns, uint32_t pred_ns) {
        ems::drv::CkpSnapshot sn{};
        sn.state = ems::drv::SyncState::FULL_SYNC;
        sn.phase_A = true;
        sn.tooth_period_ns = period_ns;
        sn.predicted_tooth_period_ns = pred_ns;
        for (uint8_t t = 0u; t < kMisfireWindowTeeth; ++t) {
            sn.tooth_index = t;
            ems::drv::misfire_on_tooth(sn);
        }
    };
    // Sem corte: deteta misfire.
    for (uint8_t w = 0u; w < kMisfireDebounceCycles; ++w) { feed(slow_1_2, normal_ns); }
    CHECK_TRUE(misfire_get_event_count(0u) >= 1u, "sem corte: misfire deteta");
    // Com corte de combustível (rev-limit fuel-only, inj mask bit0): não acumula.
    misfire_reset();
    ecu_sched_set_inj_inhibit_mask(0x01u);
    for (uint8_t w = 0u; w < kMisfireDebounceCycles; ++w) { feed(slow_1_2, normal_ns); }
    CHECK_EQ(misfire_get_event_count(0u), 0u, "SPK-2: corte fuel-only não gera falso misfire");
    ecu_sched_set_inj_inhibit_mask(0u);
    ecu_sched_test_reset();
}

void test_math_misfire_window_wrap(void) {
    using namespace ems::engine;
    section("MATH (SPK-1): janela de potência faz wrap no gap 60-2 (TDC no dente 50)");
    const uint16_t saved_trig = cfg::g_eng_cfg.trigger_tooth0_engine_deg;
    // Trigger 420° → TDC cyl0 em rel=300° → dente 50, fase A. Janela 50..57 (A) + 0..1 (B).
    cfg::g_eng_cfg.trigger_tooth0_engine_deg = 420u;
    misfire_rebuild_map();
    misfire_reset();
    ecu_sched_test_reset();
    const uint32_t normal_ns = kNormalPeriod * 16u;
    const uint32_t slow_1_2  = static_cast<uint32_t>(normal_ns * 12u / 10u);
    auto feed_wrap = [&](uint32_t period_ns, uint32_t pred_ns) {
        ems::drv::CkpSnapshot sn{};
        sn.state = ems::drv::SyncState::FULL_SYNC;
        sn.tooth_period_ns = period_ns;
        sn.predicted_tooth_period_ns = pred_ns;
        for (uint8_t t = 50u; t < 58u; ++t) {
            sn.phase_A = true; sn.tooth_index = t;
            ems::drv::misfire_on_tooth(sn);
        }
        for (uint8_t t = 0u; t < 2u; ++t) {   // wrap: dente 0/1 da revolução seguinte
            sn.phase_A = false; sn.tooth_index = t;
            ems::drv::misfire_on_tooth(sn);
        }
    };
    for (uint8_t w = 0u; w < kMisfireDebounceCycles; ++w) { feed_wrap(slow_1_2, normal_ns); }
    CHECK_TRUE(misfire_get_event_count(0u) >= 1u,
               "SPK-1: janela com wrap no gap deteta misfire (antes: silenciosamente desativada)");
    cfg::g_eng_cfg.trigger_tooth0_engine_deg = saved_trig;
    misfire_rebuild_map();
    misfire_reset();
    ecu_sched_test_reset();
}

void test_math_crc32_table(void) {
    section("CRC-32 (COM-4): table-driven bit-exata com a variante bitwise");
    // Vetor conhecido: CRC-32/ISO-HDLC de "123456789" = 0xCBF43926.
    const uint8_t vec[] = {'1','2','3','4','5','6','7','8','9'};
    CHECK_EQ(ems::hal::crc32_calc(vec, 9u), 0xCBF43926u, "check value \"123456789\"");
    auto bitwise = [](const uint8_t* d, uint32_t n) {
        uint32_t crc = 0xFFFFFFFFu;
        for (uint32_t i = 0u; i < n; ++i) {
            crc ^= d[i];
            for (uint8_t k = 0u; k < 8u; ++k) {
                const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
                crc = (crc >> 1u) ^ (0xEDB88320u & mask);
            }
        }
        return ~crc;
    };
    uint8_t buf[300];
    for (uint32_t i = 0u; i < sizeof(buf); ++i) { buf[i] = static_cast<uint8_t>(i * 37u + 11u); }
    const uint32_t lens[] = {0u, 1u, 7u, 64u, 86u, 208u, 294u, 300u};
    for (uint32_t n : lens) {
        CHECK_EQ(ems::hal::crc32_calc(buf, n), bitwise(buf, n), "table == bitwise (vários comprimentos)");
    }
}


