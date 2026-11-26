#include "test/harness.h"
#include "test/fixtures.h"
#include "test/ui_helpers.h"

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>

#include "engine/etb_control.h"
#include "engine/etb_autocal.h"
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
#include "engine/limp_gating.h"
#include "engine/cut_reason.h"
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

void test_etb_driver_adc_to_percent(void) {
    section("etb_driver_adc_to_percent");

    // Below ETB_TPS_NORMAL_MIN (400) → 0 %
    CHECK_NEAR(etb_driver_adc_to_percent(0u),   0.0f, 0.01f, "adc=0 → 0%");
    CHECK_NEAR(etb_driver_adc_to_percent(200u), 0.0f, 0.01f, "adc=ADC_MIN(200) → 0%");
    CHECK_NEAR(etb_driver_adc_to_percent(399u), 0.0f, 0.01f, "adc=399 < NORMAL_MIN → 0%");
    CHECK_NEAR(etb_driver_adc_to_percent(400u), 0.0f, 0.01f, "adc=NORMAL_MIN(400) → 0%");

    // Above ETB_TPS_NORMAL_MAX (3700) → 100 %
    CHECK_NEAR(etb_driver_adc_to_percent(3700u), 100.0f, 0.01f, "adc=NORMAL_MAX(3700) → 100%");
    CHECK_NEAR(etb_driver_adc_to_percent(3900u), 100.0f, 0.01f, "adc=ADC_MAX(3900) → 100%");
    CHECK_NEAR(etb_driver_adc_to_percent(4095u), 100.0f, 0.01f, "adc=4095 → 100%");

    // Mid-point: (400+3700)/2 = 2050 → 50 %
    CHECK_NEAR(etb_driver_adc_to_percent(2050u), 50.0f, 0.1f, "adc=2050 → ~50%");

    // Just above NORMAL_MIN → tiny positive value
    CHECK_TRUE(etb_driver_adc_to_percent(401u) > 0.0f, "adc=401 > NORMAL_MIN → >0%");
}

void test_etb_driver_init_and_state(void) {
    section("etb_driver_init / get_state");

    drv_setup();
    CHECK_EQ(etb_driver_get_state(), ETB_DRV_STATE_OFF, "state=OFF before init");

    const bool ok = etb_driver_init();
    CHECK_TRUE(ok, "init returns true with valid ADC");
    CHECK_EQ(etb_driver_get_state(), ETB_DRV_STATE_READY, "state=READY after init");
}

void test_etb_driver_init_fault_tps1_open(void) {
    section("etb_driver_init fault: TPS1 open (ADC below min)");

    etb_driver_test_reset();
    using namespace ems::hal;
    // t1 = 100 < ETB_TPS_ADC_MIN(200) → TPS1_OPEN
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 100u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 2050u);

    const bool ok = etb_driver_init();
    CHECK_FALSE(ok, "init fails when TPS1 open");
    CHECK_EQ(etb_driver_get_state(), ETB_DRV_STATE_FAULT, "state=FAULT on TPS1 open");
}

void test_etb_driver_init_fault_tps2_short(void) {
    section("etb_driver_init fault: TPS2 short (ADC above max)");

    etb_driver_test_reset();
    using namespace ems::hal;
    // t2 = 4000 > ETB_TPS_ADC_MAX(3900) → TPS2_SHORT
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 2050u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 4000u);

    const bool ok = etb_driver_init();
    CHECK_FALSE(ok, "init fails when TPS2 short");
    CHECK_EQ(etb_driver_get_state(), ETB_DRV_STATE_FAULT, "state=FAULT on TPS2 short");
}

void test_etb_driver_read_sensors_valid(void) {
    section("etb_driver_read_sensors: valid reading");

    drv_setup();
    etb_driver_init();

    etb_driver_data_t data{};
    const etb_driver_fault_t fault = etb_driver_read_sensors(&data);
    CHECK_EQ(fault, ETB_DRV_OK, "read_sensors → OK");
    CHECK_EQ(data.tps1_raw, 2050u, "tps1_raw captured");
    CHECK_EQ(data.tps2_raw, 2050u, "tps2_raw captured");
    CHECK_NEAR(data.tps_validated, 50.0f, 0.5f, "tps_validated ≈ 50%");
}

void test_etb_driver_read_sensors_mismatch(void) {
    section("etb_driver_read_sensors: TPS mismatch (diff > 12%)");

    drv_setup();
    etb_driver_init();  // init with matching values

    // Now inject mismatched values: TPS1=0%, TPS2=50% → diff=50% > 12%
    using namespace ems::hal;
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 400u);   // 0%
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 2050u);  // 50%

    etb_driver_data_t data{};
    const etb_driver_fault_t fault = etb_driver_read_sensors(&data);
    CHECK_EQ(fault, ETB_DRV_FAULT_TPS_MISMATCH, "large TPS diff → MISMATCH fault");
}

void test_etb_driver_read_sensors_null(void) {
    section("etb_driver_read_sensors: null pointer guard");

    drv_setup();
    etb_driver_init();

    const etb_driver_fault_t fault = etb_driver_read_sensors(nullptr);
    CHECK_EQ(fault, ETB_DRV_FAULT_NOT_INITIALIZED, "nullptr → NOT_INITIALIZED");
}

void test_etb_driver_set_motor_pwm(void) {
    section("etb_driver_set_motor_pwm");

    etb_driver_test_reset();
    // Not READY → rejected
    CHECK_FALSE(etb_driver_set_motor_pwm(500), "set_motor_pwm false when not READY");

    drv_setup();
    etb_driver_init();

    CHECK_TRUE(etb_driver_set_motor_pwm(0),    "pwm=0 accepted");
    CHECK_TRUE(etb_driver_set_motor_pwm(512),  "pwm=+512 accepted");
    CHECK_TRUE(etb_driver_set_motor_pwm(1023), "pwm=+1023 (max) accepted");
    CHECK_TRUE(etb_driver_set_motor_pwm(-512), "pwm=-512 accepted");
    CHECK_TRUE(etb_driver_set_motor_pwm(-1023),"pwm=-1023 (min) accepted");
    // Values beyond ±1023 are clamped but still accepted
    CHECK_TRUE(etb_driver_set_motor_pwm(2000), "pwm=2000 clamped+accepted");
    CHECK_TRUE(etb_driver_set_motor_pwm(-2000),"pwm=-2000 clamped+accepted");
}

void test_etb_apply_output(void) {
    section("etb_apply_output: PID -> ponte H (escala, sinal, shutdown)");
    using ems::engine::etb_apply_output;

    drv_setup();
    etb_driver_init();
    etb_apply_output(true, true, true, 500);
    CHECK_EQ(etb_driver_test_motor_pwm(), 511, "+50,0 % -> PWM +511 (abre)");
    etb_apply_output(true, true, true, -500);
    CHECK_EQ(etb_driver_test_motor_pwm(), -511, "-50,0 % -> PWM -511 (fecha)");
    etb_apply_output(true, true, true, 1000);
    CHECK_EQ(etb_driver_test_motor_pwm(), 1023, "+100 % -> PWM +1023");
    etb_apply_output(true, true, true, -1000);
    CHECK_EQ(etb_driver_test_motor_pwm(), -1023, "-100 % -> PWM -1023");
    etb_apply_output(true, true, true, 3000);
    CHECK_EQ(etb_driver_test_motor_pwm(), 1023, "acima de +100 % limita em +1023");
    etb_apply_output(true, true, true, -3000);
    CHECK_EQ(etb_driver_test_motor_pwm(), -1023, "abaixo de -100 % limita em -1023");
    etb_apply_output(true, true, true, 0);
    CHECK_EQ(etb_driver_test_motor_pwm(), 0, "0 % -> PWM 0");

    // Qualquer condição de segurança derruba o PWM (mola devolve a lâmina).
    etb_apply_output(true, true, true, 800);
    etb_apply_output(false, true, true, 800);
    CHECK_EQ(etb_driver_test_motor_pwm(), 0, "enable_request=0 -> shutdown");
    etb_apply_output(true, true, true, 800);
    etb_apply_output(true, false, true, 800);
    CHECK_EQ(etb_driver_test_motor_pwm(), 0, "PID inativo -> shutdown");
    etb_apply_output(true, true, true, 800);
    etb_apply_output(true, true, false, 800);
    CHECK_EQ(etb_driver_test_motor_pwm(), 0, "driver não inicializado -> shutdown");

    // Driver fora de READY recusa o PWM: a função não deixa lixo no registrador.
    etb_driver_test_reset();
    etb_apply_output(true, true, true, 800);
    CHECK_EQ(etb_driver_test_motor_pwm(), 0, "driver recusou -> PWM 0");
}

void test_etb_rev_cut_request(void) {
    section("etb_rev_cut_request: limitador de giro ou limp acima de 3000 rpm");
    using ems::engine::etb_rev_cut_request;
    CHECK_TRUE(etb_rev_cut_request(true, false), "limitador ativo corta");
    CHECK_TRUE(etb_rev_cut_request(false, true), "corte de limp ativo corta");
    CHECK_TRUE(etb_rev_cut_request(true, true), "os dois ativos cortam");
    CHECK_FALSE(etb_rev_cut_request(false, false), "nenhum ativo: não corta");
}

void test_etb_follow_fault(void) {
    section("etb_control: watchdog de seguimento (borboleta que não segue o alvo)");
    etb_cal_valid = 1u;
    etb_kp_x10 = 120u; etb_ki_x10 = 8u; etb_kd_x10 = 0u;
    ems::engine::etb_control_follow_fault_clear();
    ems::engine::etb_control_reset();

    // Alvo 80%, medido 0%: PID satura em +100%. Antes de 1 s ainda ativo.
    ems::engine::EtbControlState s{};
    for (int i = 0; i < 74; ++i) { s = ems::engine::etb_control_update(800u, 0u, true, 20u); }
    CHECK_TRUE(s.active, "1480 ms saturado sem seguir: ainda ativo");
    CHECK_FALSE(ems::engine::etb_control_follow_fault(), "sem falha antes de 1,5 s");
    s = ems::engine::etb_control_update(800u, 0u, true, 20u);
    CHECK_TRUE(ems::engine::etb_control_follow_fault(), "1,5 s saturado sem seguir: falha");
    CHECK_FALSE(s.active, "falha: ETB desativado (mola)");
    CHECK_EQ(s.output_pct_x10, 0, "falha: saída 0");
    s = ems::engine::etb_control_update(100u, 100u, true, 20u);
    CHECK_FALSE(s.active, "falha trava mesmo com erro zero");
    // Recuperação (o main a aciona com o motor parado há 2 s): destrava e volta a controlar.
    ems::engine::etb_control_follow_fault_clear();
    s = ems::engine::etb_control_update(100u, 100u, true, 20u);
    CHECK_TRUE(s.active, "depois do clear o ETB volta a controlar");
    CHECK_FALSE(ems::engine::etb_control_follow_fault(), "falha limpa");

    // Seguindo normalmente (erro pequeno) nunca dispara.
    ems::engine::etb_control_follow_fault_clear();
    ems::engine::etb_control_reset();
    for (int i = 0; i < 200; ++i) { s = ems::engine::etb_control_update(500u, 480u, true, 20u); }
    CHECK_FALSE(ems::engine::etb_control_follow_fault(), "erro pequeno: sem falha");
    ems::engine::etb_control_follow_fault_clear();
    ems::engine::etb_control_reset();
}

void test_etb_follow_rearm_once(void) {
    section("etb follow: um rearme com motor parado, pedal baixo e TPS que mexeu");
    using ems::engine::DiagnosticCode;
    using ems::engine::DiagnosticManager;
    using ems::engine::EtbFollowAction;
    using ems::engine::etb_control_follow_fault;
    using ems::engine::etb_control_follow_fault_clear;
    using ems::engine::etb_control_reset;
    using ems::engine::etb_control_update;
    using ems::engine::etb_follow_recovery_tick;
    using ems::engine::etb_idle_open_pct_x10;

    etb_cal_valid = 1u;
    etb_kp_x10 = 120u;
    etb_ki_x10 = 8u;
    etb_kd_x10 = 0u;
    etb_idle_open_pct_x10 = 80u;
    etb_control_follow_fault_clear();
    etb_control_reset();
    ems::engine::limp_gating_test_reset();
    DiagnosticManager::clear_fault(DiagnosticCode::ETB_FOLLOW_FAULT);

    auto trip = [](uint16_t measured) {
        etb_control_reset();
        for (int i = 0; i < 75; ++i) {
            (void)etb_control_update(800u, measured, true, 20u);
        }
    };
    auto etb_cut = []() {
        ems::engine::LimpGatingInputs in{};
        in.rpm_x10 = 20000u;
        in.map_bar_x100 = 100u;
        in.oil_press_bar_x1000 = 4000u;
        in.full_sync = true;
        in.clt_degc_x10 = 900;
        (void)ems::engine::limp_gating_update(in);
        return (ems::engine::g_fuel_cut_reasons & ems::engine::kFuelCutEtbFault) != 0u;
    };

    trip(0u);
    CHECK_TRUE(etb_control_follow_fault(), "1,5 s sem seguir trava");
    DiagnosticManager::report_fault(DiagnosticCode::ETB_FOLLOW_FAULT,
                                    ems::engine::FaultSeverity::ERROR);
    ems::engine::limp_gating_report_etb_problem();
    CHECK_TRUE(etb_cut(), "limp de ETB ativo com a falha");

    EtbFollowAction act = etb_follow_recovery_tick(1000u, 0u, 0u, 0u);
    act = etb_follow_recovery_tick(3000u, 0u, 0u, 0u);
    CHECK_TRUE(act == EtbFollowAction::Hold, "TPS congelado no valor da falha não rearma");
    CHECK_TRUE(etb_control_follow_fault(), "falha continua com a lâmina parada");

    act = etb_follow_recovery_tick(3000u, 0u, etb_idle_open_pct_x10, 40u);
    CHECK_TRUE(act == EtbFollowAction::Hold, "pedal no limiar de idle não conta como abaixo");
    CHECK_TRUE(etb_control_follow_fault(), "falha continua com o pedal em cima");

    act = etb_follow_recovery_tick(3000u, 800u, 0u, 40u);
    CHECK_TRUE(act == EtbFollowAction::Hold, "rpm diferente de zero não rearma");
    act = etb_follow_recovery_tick(3000u, 0u, 0u, 40u);
    act = etb_follow_recovery_tick(4999u, 0u, 0u, 40u);
    CHECK_TRUE(act == EtbFollowAction::Hold, "menos de 2 s parado não rearma");
    act = etb_follow_recovery_tick(5000u, 0u, 0u, 10u);
    CHECK_TRUE(act == EtbFollowAction::Hold, "TPS mexeu só 1,0% (ruído): não rearma");
    act = etb_follow_recovery_tick(5000u, 0u, 0u, 40u);
    CHECK_TRUE(act == EtbFollowAction::Rearm, "parado 2 s, pedal baixo e TPS mexeu: um rearme");
    CHECK_FALSE(etb_control_follow_fault(), "rearme solta o PID");
    CHECK_TRUE(DiagnosticManager::is_fault_active(DiagnosticCode::ETB_FOLLOW_FAULT),
               "rearme não apaga o DTC");
    CHECK_FALSE(etb_cut(), "rearme solta o limp de ETB");

    trip(40u);
    CHECK_TRUE(etb_control_follow_fault(), "segunda falha trava de novo");
    act = etb_follow_recovery_tick(5000u, 0u, 0u, 40u);
    act = etb_follow_recovery_tick(8000u, 0u, 0u, 90u);
    CHECK_TRUE(act == EtbFollowAction::Hold, "segunda falha não tem outro rearme");
    CHECK_TRUE(etb_control_follow_fault(), "segunda falha fica travada");
    CHECK_TRUE(DiagnosticManager::is_fault_active(DiagnosticCode::ETB_FOLLOW_FAULT),
               "DTC continua na segunda falha");

    etb_control_follow_fault_clear();
    DiagnosticManager::clear_fault(DiagnosticCode::ETB_FOLLOW_FAULT);
    trip(0u);
    DiagnosticManager::report_fault(DiagnosticCode::ETB_FOLLOW_FAULT,
                                    ems::engine::FaultSeverity::ERROR);
    (void)etb_follow_recovery_tick(10000u, 0u, 0u, 0u);
    act = etb_follow_recovery_tick(12000u, 0u, 0u, 20u);
    CHECK_TRUE(act == EtbFollowAction::Rearm, "depois de um clear o orçamento volta");
    (void)etb_control_update(20u, 20u, true, 1500u);
    act = etb_follow_recovery_tick(12000u, 0u, 0u, 20u);
    CHECK_TRUE(act == EtbFollowAction::ClearDtc, "1,5 s dentro da faixa pede para limpar o DTC");
    CHECK_TRUE(DiagnosticManager::is_fault_active(DiagnosticCode::ETB_FOLLOW_FAULT),
               "o pedido não limpa o DTC sozinho");
    DiagnosticManager::clear_fault(DiagnosticCode::ETB_FOLLOW_FAULT);
    CHECK_FALSE(DiagnosticManager::is_fault_active(DiagnosticCode::ETB_FOLLOW_FAULT),
                "o main limpa o DTC no ClearDtc");

    trip(20u);
    (void)etb_follow_recovery_tick(13000u, 0u, 0u, 20u);
    act = etb_follow_recovery_tick(15000u, 0u, 0u, 70u);
    CHECK_TRUE(act == EtbFollowAction::Rearm, "falha nova, depois do sucesso, rearma outra vez");
    CHECK_FALSE(etb_control_follow_fault(), "o novo rearme solta o PID");

    etb_control_follow_fault_clear();
    etb_control_reset();
    ems::engine::limp_gating_test_reset();
}

void test_etb_driver_shutdown(void) {
    section("etb_driver_shutdown");

    drv_setup();
    etb_driver_init();
    etb_driver_set_motor_pwm(800);

    etb_driver_shutdown();
    // Driver must remain usable (state not changed to FAULT by shutdown)
    CHECK_TRUE(etb_driver_set_motor_pwm(0), "driver still usable after shutdown");
}

void test_etb_driver_clear_fault(void) {
    section("etb_driver_clear_fault");

    // Trigger fault on init
    etb_driver_test_reset();
    using namespace ems::hal;
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 100u);  // TPS1 open
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 2050u);
    etb_driver_init();
    CHECK_EQ(etb_driver_get_state(), ETB_DRV_STATE_FAULT, "pre-cond: FAULT state");

    // Fix ADC, then clear fault (clear_fault calls etb_driver_init internally)
    drv_set_valid_adc();
    etb_driver_clear_fault();
    CHECK_EQ(etb_driver_get_state(), ETB_DRV_STATE_READY, "state=READY after clear_fault");
}

// ═══════════════════════════════════════════════════════════════════════════════
// ETB CONTROL TESTS
// ═══════════════════════════════════════════════════════════════════════════════

void test_etb_set_get_drive_mode(void) {
    section("etb_set_drive_mode / etb_get_drive_mode");

    etb_ctrl_setup();
    etb_control_init();

    etb_set_drive_mode(ETB_MODE_ECO);
    CHECK_EQ(etb_get_drive_mode(), ETB_MODE_ECO, "mode=ECO");

    etb_set_drive_mode(ETB_MODE_SPORT);
    CHECK_EQ(etb_get_drive_mode(), ETB_MODE_SPORT, "mode=SPORT");

    etb_set_drive_mode(ETB_MODE_RAIN);
    CHECK_EQ(etb_get_drive_mode(), ETB_MODE_RAIN, "mode=RAIN");

    etb_set_drive_mode(ETB_MODE_NORMAL);
    CHECK_EQ(etb_get_drive_mode(), ETB_MODE_NORMAL, "mode=NORMAL");

    // Out-of-range mode must be rejected; current mode unchanged
    etb_set_drive_mode(static_cast<etb_drive_mode_t>(99));
    CHECK_EQ(etb_get_drive_mode(), ETB_MODE_NORMAL, "invalid mode rejected");
}

void test_etb_is_ready(void) {
    section("etb_is_ready");

    etb_ctrl_setup();
    etb_control_init();
    CHECK_TRUE(etb_is_ready(), "ready after successful init");
}

void test_etb_enter_limp_mode(void) {
    section("etb_enter_limp_mode");

    etb_ctrl_setup();
    etb_control_init();
    CHECK_TRUE(etb_is_ready(), "pre-cond: ready");

    etb_enter_limp_mode();
    CHECK_FALSE(etb_is_ready(), "not ready after limp");
}

void test_etb_set_idle_control_and_spark_trim(void) {
    section("etb_set_idle_control / etb_get_idle_spark_trim");

    etb_ctrl_setup();
    etb_control_init();

    // Activate idle at 850 RPM target
    etb_set_idle_control(true, 850.0f);

    // rpm=800 → idle_error=50 < 100 → trim = (int16_t)(50 * 0.5) = 25
    etb_control_loop(0.0f, 800.0f, 10.0f);
    const int16_t trim_active = ems::engine::etb_get_idle_spark_trim();
    CHECK_NEAR(static_cast<float>(trim_active), 25.0f, 5.0f,
               "idle trim ≈ 25 at 50 RPM under target");

    // Deactivate idle → trim must return to 0
    etb_set_idle_control(false, 0.0f);
    etb_control_loop(0.0f, 800.0f, 10.0f);
    const int16_t trim_off = ems::engine::etb_get_idle_spark_trim();
    CHECK_EQ(trim_off, 0, "trim=0 when idle disabled");
}

void test_etb_get_throttle_position(void) {
    section("etb_get_throttle_position");

    etb_ctrl_setup();
    // ADC at 2050 → tps_validated ≈ 50%
    etb_control_init();
    etb_control_loop(50.0f, 3000.0f, 10.0f);

    const float pos = etb_get_throttle_position();
    CHECK_NEAR(pos, 50.0f, 1.0f, "throttle_position ≈ 50% at mid ADC");
}

void test_etb_control_loop_rpm_cutoff(void) {
    section("etb_control_loop: RPM over-rev cutoff");

    etb_ctrl_setup();
    etb_control_init();

    // RPM way above cutoff (7000) — must not crash, position remains valid
    etb_control_loop(100.0f, 8000.0f, 10.0f);
    const float pos = etb_get_throttle_position();
    CHECK_TRUE(pos >= 0.0f && pos <= 100.0f, "throttle_position in [0,100] during RPM cut");
}

void test_etb_control_loop_sensor_fault_triggers_limp(void) {
    section("etb_control_loop: sensor fault during loop triggers limp");

    etb_ctrl_setup();
    etb_control_init();
    CHECK_TRUE(etb_is_ready(), "pre-cond: ready");

    // Inject TPS1 fault AFTER successful init
    using namespace ems::hal;
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 100u);  // < ADC_MIN → open

    etb_control_loop(50.0f, 3000.0f, 10.0f);
    CHECK_FALSE(etb_is_ready(), "limp mode engaged after TPS fault in loop");
}

// ═══════════════════════════════════════════════════════════════════════════════
// ETB AUTOCAL (power-on) TESTS
// ═══════════════════════════════════════════════════════════════════════════════

static void autocal_tick_n(int n, uint32_t rpm_x10 = 0u) {
    for (int i = 0; i < n; ++i) {
        ems::engine::etb_autocal_tick(2u, rpm_x10);
    }
}

static void autocal_setup(void) {
    etb_ctrl_setup();
    etb_control_init();
    ems::engine::etb_autocal_test_reset();
    ems::hal::nvm_test_reset();   // isola o registro EtbCalRecord entre testes
    etb_harness_present = 1u;
    etb_cal_valid       = 0u;
    etb_tps1_raw_min = 200u;  etb_tps1_raw_max = 3895u;
    etb_tps2_raw_min = 200u;  etb_tps2_raw_max = 3895u;
}

void test_etb_autocal_success(void) {
    section("etb_autocal: varredura completa aplica cal em RAM");

    autocal_setup();
    ems::engine::etb_autocal_start();
    CHECK_TRUE(ems::engine::etb_autocal_active(), "start → active");
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Closing),
             "estado inicial = Closing");

    // Batente fechado: raw estabiliza em 600/650
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 600u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 650u);
    autocal_tick_n(250);   // 500 ms ≥ min-phase 400 ms + settle 50 ms
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Opening),
             "batente fechado detectado → Opening");

    // Batente aberto: raw estabiliza em 3500/3450.
    // 200 ticks: transição p/ Release ocorre em ~150 (min-phase 400ms conta
    // desde a entrada em Opening, 50 ticks atrás) — fica DENTRO do Release
    // (100ms < 200ms) para validar o estado intermediário.
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 3500u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 3450u);
    autocal_tick_n(200);
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Release),
             "batente aberto detectado → Release");

    autocal_tick_n(110);   // release 200 ms
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Done),
             "varredura completa → Done");
    CHECK_FALSE(ems::engine::etb_autocal_active(), "não mais active");
    CHECK_EQ(etb_tps1_raw_min, 600u,  "tps1 min = raw fechado");
    CHECK_EQ(etb_tps1_raw_max, 3500u, "tps1 max = raw aberto");
    CHECK_EQ(etb_tps2_raw_min, 650u,  "tps2 min = raw fechado");
    CHECK_EQ(etb_tps2_raw_max, 3450u, "tps2 max = raw aberto");
    CHECK_EQ(etb_cal_valid, 1u, "etb_cal_valid=1 em RAM após sucesso");
}

void test_etb_autocal_abort_engine_turning(void) {
    section("etb_autocal: aborta se o motor gira durante a varredura");

    autocal_setup();
    ems::engine::etb_autocal_start();
    autocal_tick_n(10);
    autocal_tick_n(1, 8000u);   // RPM aparece a meio da varredura
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Failed),
             "rpm≠0 → Failed");
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_fail_reason()),
             static_cast<int>(ems::engine::EtbAutocalFail::EngineTurning),
             "razão = EngineTurning");
    CHECK_EQ(etb_cal_valid, 0u, "cal de flash preservada (valid inalterado)");
    CHECK_EQ(etb_tps1_raw_min, 200u, "raw_min inalterado após abort");

    // Partida antes do sync: rpm_x10 ainda é 0, mas já chegam bordas do CKP.
    autocal_setup();
    ems::engine::etb_autocal_start();
    autocal_tick_n(10);
    ems::drv::g_diag_isr_count = ems::drv::g_diag_isr_count + 2u;   // 2 bordas: pode ser ruído
    autocal_tick_n(1);
    CHECK_TRUE(ems::engine::etb_autocal_active(), "2 bordas de CKP: varredura continua");
    ems::drv::g_diag_isr_count = ems::drv::g_diag_isr_count + 1u;   // 3ª borda: girando
    autocal_tick_n(1);
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_fail_reason()),
             static_cast<int>(ems::engine::EtbAutocalFail::EngineTurning),
             "3 bordas de CKP com rpm=0 → EngineTurning");
}

void test_etb_autocal_span_too_small(void) {
    section("etb_autocal: curso implausível mantém cal de flash");

    autocal_setup();
    ems::engine::etb_autocal_start();

    // Batentes a apenas 400 counts de distância (< kMinSpan 800)
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 2000u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 2000u);
    autocal_tick_n(250);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 2400u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 2400u);
    autocal_tick_n(250);
    autocal_tick_n(110);
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Failed),
             "span < mínimo → Failed");
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_fail_reason()),
             static_cast<int>(ems::engine::EtbAutocalFail::SpanTooSmall),
             "razão = SpanTooSmall");
    CHECK_EQ(etb_cal_valid, 0u, "cal_valid inalterado");
    CHECK_EQ(etb_tps1_raw_min, 200u, "raw_min inalterado");
}

void test_etb_autocal_persist_and_fallback(void) {
    section("etb_autocal: persiste última cal e aplica como fallback no boot");

    // Power-on #1: varredura completa → deve persistir o registro NVM
    autocal_setup();
    ems::engine::etb_autocal_start();
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 600u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 650u);
    autocal_tick_n(250);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 3500u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 3450u);
    autocal_tick_n(250);
    autocal_tick_n(110);
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Done), "power-on #1 → Done");

    ems::hal::EtbCalRecord rec{};
    CHECK_TRUE(ems::hal::nvm_load_etb_cal(&rec), "registro NVM gravado após sucesso");
    CHECK_EQ(rec.tps1_min, 600u,  "NVM tps1_min");
    CHECK_EQ(rec.tps1_max, 3500u, "NVM tps1_max");
    CHECK_EQ(rec.tps2_min, 650u,  "NVM tps2_min");
    CHECK_EQ(rec.tps2_max, 3450u, "NVM tps2_max");

    // Power-on #2: RAM volta aos defaults de flash; start() deve aplicar o
    // fallback ANTES da varredura terminar
    ems::engine::etb_autocal_test_reset();
    etb_cal_valid = 0u;
    etb_tps1_raw_min = 200u;  etb_tps1_raw_max = 3895u;
    etb_tps2_raw_min = 200u;  etb_tps2_raw_max = 3895u;
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS1, 2050u);
    adc_test_set_raw_primary(AdcPrimaryChannel::ETB_TPS2, 2050u);

    ems::engine::etb_autocal_start();
    CHECK_TRUE(ems::engine::etb_autocal_active(), "power-on #2: varredura em curso");
    CHECK_EQ(etb_tps1_raw_min, 600u,  "fallback tps1_min aplicado no start");
    CHECK_EQ(etb_tps1_raw_max, 3500u, "fallback tps1_max aplicado no start");
    CHECK_EQ(etb_cal_valid, 1u, "cal_valid=1 já no start (fallback)");

    // Partida interrompe a varredura → mantém o fallback, não os defaults
    autocal_tick_n(1, 8000u);
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Failed),
             "partida a meio → Failed");
    CHECK_EQ(etb_tps1_raw_min, 600u, "cal do power-on anterior preservada");
    CHECK_EQ(etb_cal_valid, 1u, "ETB continua operável com a última cal");
}

void test_etb_autocal_skip_no_harness(void) {
    section("etb_autocal: sem chicote ETB → Skipped");

    autocal_setup();
    etb_harness_present = 0u;
    ems::engine::etb_autocal_start();
    CHECK_EQ(static_cast<int>(ems::engine::etb_autocal_state()),
             static_cast<int>(ems::engine::EtbAutocalState::Skipped),
             "harness ausente → Skipped");
    CHECK_FALSE(ems::engine::etb_autocal_active(), "não active");
    CHECK_EQ(etb_cal_valid, 0u, "cal de flash preservada");
}

// ═══════════════════════════════════════════════════════════════════════════════
// TORQUE MANAGER TESTS
// ═══════════════════════════════════════════════════════════════════════════════

void test_etb_cpp_update(void) {
    section("etb_control (C++ ns): reset / update / test_get_integrator");

    // etb_control_update requires etb_cal_valid != 0
    etb_cal_valid = 1u;
    etb_kp_x10  = 120u;  // kp = 12.0
    etb_ki_x10  = 8u;
    etb_kd_x10  = 40u;

    ems::engine::etb_control_reset();
    CHECK_EQ(ems::engine::etb_control_test_get_integrator(), 0, "integrator=0 after reset");

    // Disabled: enable_request=false → output inactive, integrator stays 0
    auto s = ems::engine::etb_control_update(500u, 0u, false, 10u);
    CHECK_FALSE(s.active, "enable=false → not active");
    CHECK_EQ(s.output_pct_x10, 0, "disabled → output=0");
    CHECK_EQ(ems::engine::etb_control_test_get_integrator(), 0, "integrator=0 when disabled");

    // Invalid calibration: etb_cal_valid=0 → disabled
    etb_cal_valid = 0u;
    s = ems::engine::etb_control_update(500u, 0u, true, 10u);
    CHECK_FALSE(s.active, "cal_invalid → not active");
    etb_cal_valid = 1u;

    // Enabled with positive error: output should be positive (opening)
    ems::engine::etb_control_reset();
    s = ems::engine::etb_control_update(500u, 0u, true, 10u);  // target=50%, measured=0%
    CHECK_TRUE(s.active, "enabled + cal_valid → active");
    CHECK_TRUE(s.output_pct_x10 > 0, "positive error → positive output");
    CHECK_EQ(s.position_error_x10, 500, "error = target - measured = 500");

    // Integrator accumulates with small error (P must stay below saturation limit).
    // kp_x10=120, error=50 (5%): P = (120*50)/10 = 600 < 1000 → not saturating.
    ems::engine::etb_control_reset();
    for (int i = 0; i < 5; ++i) {
        ems::engine::etb_control_update(50u, 0u, true, 10u);  // 5% error, small P
    }
    CHECK_TRUE(ems::engine::etb_control_test_get_integrator() > 0,
               "integrator grows with sustained small error");

    // No error (target == measured): integrator should stop growing
    ems::engine::etb_control_reset();
    ems::engine::etb_control_update(300u, 300u, true, 10u);
    CHECK_EQ(ems::engine::etb_control_test_get_integrator(), 0, "no error → integrator stays 0");
}

// ═══════════════════════════════════════════════════════════════════════════
// TORQUE MANAGER — C++ namespace (ems::engine)
// ═══════════════════════════════════════════════════════════════════════════


void test_etb_d_term_saturates(void) {
    section("etb_control: termo D satura em +/-100000 sem estourar (clamp_i64, sem STL)");
    etb_cal_valid = 1u;
    const auto kp = etb_kp_x10; const auto ki = etb_ki_x10; const auto kd = etb_kd_x10;
    etb_kp_x10 = 0u; etb_ki_x10 = 0u; etb_kd_x10 = 60000u;   // D isolado, ganho enorme

    ems::engine::etb_control_reset();
    ems::engine::etb_control_update(0u, 0u, true, 1u);        // 1ª chamada só arma o erro anterior
    auto s = ems::engine::etb_control_update(1000u, 0u, true, 1u);   // degrau de +100% em 1 ms
    CHECK_EQ(s.output_pct_x10, 1000, "degrau positivo: D saturado → saída no limite +100%");

    ems::engine::etb_control_reset();
    ems::engine::etb_control_update(0u, 1000u, true, 1u);
    s = ems::engine::etb_control_update(0u, 0u, true, 1u);   // erro sobe de -1000 a 0: derivada positiva grande
    CHECK_TRUE(s.output_pct_x10 >= -1000 && s.output_pct_x10 <= 1000, "saída sempre dentro de +/-100%");

    ems::engine::etb_control_reset();
    ems::engine::etb_control_update(1000u, 0u, true, 1u);
    s = ems::engine::etb_control_update(0u, 1000u, true, 1u);   // degrau de -200% de erro em 1 ms
    CHECK_EQ(s.output_pct_x10, -1000, "degrau negativo: D saturado → saída no limite -100%");

    etb_kp_x10 = kp; etb_ki_x10 = ki; etb_kd_x10 = kd;
    ems::engine::etb_control_reset();
}

void test_etb_d_scale_no_saturation(void) {
    section("etb PID (SEG-3): termo D não satura a ponte com 0,1% de Δerro");
    etb_cal_valid = 1u;
    const auto kp = etb_kp_x10; const auto ki = etb_ki_x10; const auto kd = etb_kd_x10;
    etb_kp_x10 = 0u; etb_ki_x10 = 0u; etb_kd_x10 = 40u;   // Kd = 0.040 s (escala corrigida)
    ems::engine::etb_control_follow_fault_clear();
    ems::engine::etb_control_reset();
    ems::engine::etb_control_update(100u, 100u, true, 2u);   // erro 0: arma o erro anterior
    const auto s = ems::engine::etb_control_update(101u, 100u, true, 2u);  // Δerro 0,1%
    // Antes: deriv=500, d=40*500/10=2000 (200%) → clamp 1000. Agora: d≈4 (0,4%).
    CHECK_TRUE(s.output_pct_x10 > 0, "D responde proporcionalmente ao Δerro");
    CHECK_TRUE(s.output_pct_x10 < 100, "D com 0,1% de Δerro NÃO satura a ponte");
    etb_kp_x10 = kp; etb_ki_x10 = ki; etb_kd_x10 = kd;
    ems::engine::etb_control_reset();
}

void test_etb_follow_saturation_blindspot(void) {
    section("etb follow (SEG-4): saturação sustentada dispara mesmo com erro <20%");
    etb_cal_valid = 1u;
    const auto kp = etb_kp_x10; const auto ki = etb_ki_x10; const auto kd = etb_kd_x10;
    etb_kp_x10 = 120u; etb_ki_x10 = 0u; etb_kd_x10 = 0u;
    ems::engine::etb_control_follow_fault_clear();
    ems::engine::etb_control_reset();
    // Erro 15% (<20%): P=120*150/10=1800 satura em 1000, mas o timer erro+sat
    // nunca acumulava (erro<200) → PWM 100% para sempre. Agora a saturação sozinha arma.
    ems::engine::EtbControlState s{};
    for (int i = 0; i < 199; ++i) { s = ems::engine::etb_control_update(150u, 0u, true, 20u); }
    CHECK_FALSE(ems::engine::etb_control_follow_fault(), "3980 ms saturado: ainda sem falha");
    s = ems::engine::etb_control_update(150u, 0u, true, 20u);
    CHECK_TRUE(ems::engine::etb_control_follow_fault(),
               "4 s saturado com erro 15%: falha (ponto cego fechado)");
    CHECK_FALSE(s.active, "falha desativa o ETB (mola)");
    CHECK_EQ(s.output_pct_x10, 0, "falha: saída 0");
    etb_kp_x10 = kp; etb_ki_x10 = ki; etb_kd_x10 = kd;
    ems::engine::etb_control_follow_fault_clear();
    ems::engine::etb_control_reset();
}
