#include "engine/auxiliaries.h"

#include <cstdint>

#include "engine/output_test.h"

#include "engine/math_utils.h"
#include "engine/table3d.h"
#include "engine/calibration.h"
#include "engine/vehicle_inputs.h"

#if __has_include("drv/ckp.h")
#include "drv/ckp.h"
#elif __has_include("ckp.h")
#include "ckp.h"
#endif

#if __has_include("drv/sensors.h")
#include "drv/sensors.h"
#elif __has_include("sensors.h")
#include "sensors.h"
#endif

#include "hal/timer.h"
#include "hal/system.h"  // millis(): relógio real, o mesmo que carimba o CAN
#include "hal/regs.h"
#include "hal/board_pinout.h"  // EMS_BOARD_IS_VGT6 — selecciona os pinos de relé

#if defined(EMS_HOST_TEST)
volatile uint32_t ems_test_aux_rcc_ahb2enr1 = 0u;
volatile uint32_t ems_test_aux_gpiob_moder = 0u;
volatile uint32_t ems_test_aux_gpiob_bsrr = 0u;
#define RCC_AHB2ENR1 ems_test_aux_rcc_ahb2enr1
#define RCC_AHB2ENR1_GPIOBEN (1u << 1u)
#define GPIOB_MODER ems_test_aux_gpiob_moder
#define GPIOB_BSRR ems_test_aux_gpiob_bsrr
// No VGT6 os relés vivem em GPIOE; os testes de host observam as mesmas
// variáveis, por isso o alias aponta para os mesmos registos simulados.
#define RCC_AHB2ENR1_GPIOEEN (1u << 4u)
#define GPIOE_MODER ems_test_aux_gpiob_moder
#define GPIOE_BSRR ems_test_aux_gpiob_bsrr
#endif

namespace {

using ems::engine::clamp_i16;

constexpr uint32_t kTick10ms = 10u;
constexpr uint32_t kTick20ms = 20u;
constexpr bool kVvtFeedbackMeasured = false;  // sem medição de fase de came: VVT parado
constexpr uint32_t kAuxTim3PwmHz = 15u;
constexpr uint32_t kAuxTim4PwmHz = 15u;

constexpr int16_t kDrpmEnableMaxX10PerSec = 2000;

constexpr uint32_t kOverboostDurationMs = 500u;
constexpr uint16_t kOverboostMarginBarX1000 = 200u;
// SEG-13: o failsafe não limpa num único tick abaixo do limiar (chatter a 20 ms
// com MAP a oscilar na fronteira). Exige MAP abaixo do limiar MENOS histerese,
// sustentado, antes de voltar ao PID.
constexpr uint16_t kOverboostExitHystBarX1000 = 100u;
constexpr uint32_t kOverboostExitMs = 500u;

constexpr uint32_t kVvtConfirmTimeoutMs = 200u;

constexpr int16_t kFanOnDegCX10 = 950;
constexpr int16_t kFanOffDegCX10 = 900;

constexpr uint32_t kPumpPrimeMs = 2000u;
// 2 s (era 3 s): corta a bomba mais cedo num acidente sem cortar prematuramente
// num calo momentâneo do motor.
constexpr uint32_t kPumpOffDelayMs = 2000u;

// Idle target RPM vs CLT — curva compartilhada com ETB idle spark
#define kWarmupPts         ems::engine::kIacWarmupPts
#define kWarmupCltAxisX10  ems::engine::iac_clt_axis_x10
#define kIdleTargetRpmX10  ems::engine::iac_idle_target_rpm_x10

// Boost target: usa global calibrável boost_target_bar_x1000[7][8] de calibration.h
// Eixo RPM fixo (abaixo). Eixo Y = marcha inteira — índice direto sem interpolação.
constexpr uint8_t kBoostRpmPts = 8u;
constexpr uint8_t kBoostGears  = 7u;
constexpr uint32_t kBoostRpmAxisX10[kBoostRpmPts] = {
    15000u, 20000u, 25000u, 30000u, 40000u, 50000u, 65000u, 80000u
};

constexpr uint8_t kVvtPts = 12u;
constexpr uint32_t kVvtRpmAxisX10[kVvtPts] = {10000u, 15000u, 20000u, 25000u, 30000u, 35000u, 40000u, 45000u, 50000u, 60000u, 70000u, 80000u};
constexpr uint32_t kVvtLoadAxisBarX1000[kVvtPts] = {300u, 400u, 500u, 600u, 700u, 800u, 900u, 1000u, 1100u, 1200u, 1400u, 1700u};

constexpr int16_t kVvtAdmTargetDegX10[kVvtPts][kVvtPts] = {
    {180, 180, 170, 160, 150, 140, 130, 120, 110, 100, 90, 80},
    {200, 200, 190, 180, 170, 160, 150, 140, 130, 120, 100, 90},
    {220, 220, 210, 200, 190, 180, 170, 160, 145, 130, 115, 100},
    {240, 240, 230, 220, 210, 200, 185, 170, 155, 140, 120, 105},
    {260, 260, 250, 240, 225, 210, 195, 180, 165, 145, 125, 110},
    {280, 280, 270, 255, 240, 225, 210, 195, 175, 155, 130, 115},
    {300, 300, 285, 270, 255, 240, 225, 205, 185, 165, 140, 120},
    {315, 315, 300, 285, 270, 250, 230, 210, 190, 170, 145, 125},
    {320, 320, 305, 290, 275, 255, 235, 215, 195, 175, 150, 130},
    {325, 325, 310, 295, 280, 260, 240, 220, 200, 180, 155, 135},
    {330, 330, 315, 300, 285, 265, 245, 225, 205, 185, 160, 140},
    {330, 330, 315, 300, 285, 265, 245, 225, 205, 185, 160, 140},
};

constexpr int16_t kVvtEscTargetDegX10[kVvtPts][kVvtPts] = {
    {60, 60, 70, 80, 90, 100, 105, 110, 115, 120, 125, 130},
    {70, 70, 80, 90, 100, 110, 115, 120, 125, 130, 135, 140},
    {80, 80, 90, 100, 110, 120, 125, 130, 135, 140, 145, 150},
    {90, 90, 100, 110, 120, 130, 135, 140, 145, 150, 155, 160},
    {100, 100, 110, 120, 130, 140, 145, 150, 155, 160, 165, 170},
    {110, 110, 120, 130, 140, 150, 155, 160, 165, 170, 175, 180},
    {120, 120, 130, 140, 150, 160, 165, 170, 175, 180, 185, 190},
    {130, 130, 140, 150, 160, 170, 175, 180, 185, 190, 195, 200},
    {140, 140, 150, 160, 170, 180, 185, 190, 195, 200, 205, 210},
    {150, 150, 160, 170, 180, 190, 195, 200, 205, 210, 215, 220},
    {160, 160, 170, 180, 190, 200, 205, 210, 215, 220, 225, 230},
    {160, 160, 170, 180, 190, 200, 205, 210, 215, 220, 225, 230},
};

// ── Bomba de combustível e ventoinha ────────────────────────────────────────
// ⚠️ VGT6: PE12 = ventoinha, PE10 = bomba.
// RGT6 (sem GPIOE): PB12 = ventoinha, PB13 = bomba.
// Escrita por BSRR, que é set/reset atómico por bit e não perturba os canais
// de INJ/IGN no mesmo porto.
#if EMS_BOARD_IS_VGT6
constexpr uint8_t kFanPin  = 12u;  // PE12
constexpr uint8_t kPumpPin = 10u;  // PE10
#define EMS_AUX_RELAY_BSRR  GPIOE_BSRR
#define EMS_AUX_RELAY_MODER GPIOE_MODER
#define EMS_AUX_RELAY_RCC_EN() (RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOEEN)
#else
constexpr uint8_t kFanPin  = 12u;  // PB12
constexpr uint8_t kPumpPin = 13u;  // PB13
#define EMS_AUX_RELAY_BSRR  GPIOB_BSRR
#define EMS_AUX_RELAY_MODER GPIOB_MODER
#define EMS_AUX_RELAY_RCC_EN() (RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOBEN)
#endif

constexpr uint32_t kFanBit = (1u << kFanPin);
constexpr uint32_t kPumpBit = (1u << kPumpPin);

struct AuxState {
    bool key_on;
    bool fan_on;
    bool pump_on;

    // FIX-9: volatile — incrementado nos slots periódicos do background loop;
    // sem volatile, o compilador pode elevar leituras para fora de estruturas
    // de controle, observando sempre o mesmo valor em comparações de timeout.
    volatile uint32_t time_ms;
    uint32_t key_on_ms;
    uint32_t rpm_zero_since_ms;

    uint16_t wg_duty_x10;
    int16_t wg_integrator_x10;
    uint32_t wg_overboost_ms;
    bool wg_failsafe;
    uint32_t wg_failsafe_clear_ms;
    uint16_t ewg_position_demand_x10;

    uint16_t vvt_esc_duty_x10;
    uint16_t vvt_adm_duty_x10;
    int16_t vvt_esc_integrator_x10;
    int16_t vvt_adm_integrator_x10;

    bool phase_prev;
    uint32_t vvt_last_phase_toggle_ms;
};

static AuxState g = {};

// gear: 0=neutro/desconhecido, 1-6; índice direto na tabela (sem interpolação no eixo Y)
uint16_t lookup_boost_target(uint32_t rpm_x10, uint8_t gear) noexcept {
    const uint8_t g  = (gear >= kBoostGears) ? (kBoostGears - 1u) : gear;
    const uint8_t xi = ems::engine::table_axis_index(kBoostRpmAxisX10, kBoostRpmPts, rpm_x10);
    const uint8_t fx = ems::engine::table_axis_frac_q8(kBoostRpmAxisX10, xi, rpm_x10);

    const int32_t v0 = static_cast<int32_t>(ems::engine::boost_target_bar_x1000[g][xi]);
    const int32_t v1 = static_cast<int32_t>(ems::engine::boost_target_bar_x1000[g][xi + 1u]);
    const int32_t v  = ems::engine::lerp_q8_s32(v0, v1, fx);

    if (v <= 0) {
        return 0u;
    }
    if (v >= 65535) {
        return 65535u;
    }
    return static_cast<uint16_t>(v);
}

int16_t lookup_vvt_target(const int16_t table[kVvtPts][kVvtPts],
                          uint32_t rpm_x10,
                          uint16_t load_bar_x1000) noexcept {
    const uint8_t xi = ems::engine::table_axis_index(kVvtRpmAxisX10, kVvtPts, rpm_x10);
    const uint8_t yi = ems::engine::table_axis_index(kVvtLoadAxisBarX1000, kVvtPts, load_bar_x1000);
    const uint8_t fx = ems::engine::table_axis_frac_q8(kVvtRpmAxisX10, xi, rpm_x10);
    const uint8_t fy = ems::engine::table_axis_frac_q8(kVvtLoadAxisBarX1000, yi, load_bar_x1000);

    const int32_t v00 = table[yi][xi];
    const int32_t v10 = table[yi][xi + 1u];
    const int32_t v01 = table[yi + 1u][xi];
    const int32_t v11 = table[yi + 1u][xi + 1u];

    const int32_t v0 = ems::engine::lerp_q8_s32(v00, v10, fx);
    const int32_t v1 = ems::engine::lerp_q8_s32(v01, v11, fx);
    const int32_t v = ems::engine::lerp_q8_s32(v0, v1, fy);

    return clamp_i16(static_cast<int16_t>(v), -1000, 3600);
}

void set_fan(bool on) noexcept {
    g.fan_on = on;
    if (on) {
        EMS_AUX_RELAY_BSRR = kFanBit;
    } else {
        EMS_AUX_RELAY_BSRR = (kFanBit << 16u);
    }
}

void set_pump(bool on) noexcept {
    g.pump_on = on;
    if (on) {
        EMS_AUX_RELAY_BSRR = kPumpBit;
    } else {
        EMS_AUX_RELAY_BSRR = (kPumpBit << 16u);
    }
}

uint16_t calc_cam_pos_est_x10(const ems::drv::CkpSnapshot& snap) noexcept {
    // tooth_index × 6,0° × 10 = tooth_index × 60 (roda 60-2: 360°/60 posições = 6°/dente)
    const uint16_t crank_deg_x10 = static_cast<uint16_t>(static_cast<uint32_t>(snap.tooth_index) * 60u);
    const uint16_t cycle_deg_x10 = snap.phase_A ? crank_deg_x10 : static_cast<uint16_t>(crank_deg_x10 + 3600u);
    return static_cast<uint16_t>(cycle_deg_x10 / 2u);
}

uint16_t iac_target_rpm_x10(int16_t clt_x10) noexcept {
    return ems::engine::interp_u16_8pt(kWarmupCltAxisX10, kIdleTargetRpmX10, kWarmupPts, clt_x10);
}

void run_wastegate_control(const ems::drv::CkpSnapshot& snap,
                           const ems::drv::SensorData& s) noexcept {
    uint8_t gear = 0u;
    // Relógio real (millis), o mesmo que carimba o último RX do CAN. g.time_ms é um contador
    // de software (soma 10 por tick, perde ticks e começa em 0): comparado com last_rx_ms em
    // millis(), a idade dava a volta, o sinal sempre expirava e a marcha ficava em 0.
    (void)ems::engine::vehicle_gear(gear, millis());  // fallback 0 se CAN off
    const uint16_t target_bar_x1000 = lookup_boost_target(snap.rpm_x10, gear);

    // SEG-13: comparação em uint32 — o cast uint16 de (target+margem) dava a volta
    // com alvo > 65335 (página sem clamp superior) e tornava o failsafe permanente.
    const uint32_t trip_bar_x1000 =
        static_cast<uint32_t>(target_bar_x1000) + kOverboostMarginBarX1000;
    const uint32_t clear_bar_x1000 = (trip_bar_x1000 > kOverboostExitHystBarX1000)
        ? (trip_bar_x1000 - kOverboostExitHystBarX1000) : 0u;
    if (s.map_bar_x1000 > trip_bar_x1000) {
        g.wg_overboost_ms += kTick20ms;
        g.wg_failsafe_clear_ms = 0u;
    } else {
        g.wg_overboost_ms = 0u;
        if (g.wg_failsafe) {
            // Saída com histerese + tempo: um tick abaixo do limiar não limpa.
            if (s.map_bar_x1000 < clear_bar_x1000) {
                g.wg_failsafe_clear_ms += kTick20ms;
                if (g.wg_failsafe_clear_ms >= kOverboostExitMs) {
                    g.wg_failsafe = false;
                    g.wg_failsafe_clear_ms = 0u;
                }
            } else {
                g.wg_failsafe_clear_ms = 0u;
            }
        }
    }

    if (g.wg_overboost_ms >= kOverboostDurationMs) {
        g.wg_failsafe = true;
    }

    if (g.wg_failsafe) {
        g.wg_duty_x10 = 1000u;  // full open on overboost
        g.wg_integrator_x10 = 0;
        g.ewg_position_demand_x10 = 1000u;
        return;
    }

    const int32_t error = static_cast<int32_t>(target_bar_x1000) - static_cast<int32_t>(s.map_bar_x1000);
    const int32_t p_x10 = (error * 8) / 100;
    g.wg_integrator_x10 = clamp_i16(
        static_cast<int16_t>(g.wg_integrator_x10 + static_cast<int16_t>(error / 100)),
        -250,
        250);

    int32_t out = p_x10 + g.wg_integrator_x10;
    if (out < 0) {
        out = 0;
    }
    if (out > 1000) {
        out = 1000;
    }

    g.wg_duty_x10 = static_cast<uint16_t>(out);
    // EWG cascata: outer loop output = position demand for inner PID (2ms loop)
    g.ewg_position_demand_x10 = g.wg_duty_x10;
}

uint16_t run_vvt_pid(int16_t target_deg_x10,
                     uint16_t pos_deg_x10,
                     int16_t& integrator_x10) noexcept {
    const int32_t error = static_cast<int32_t>(target_deg_x10) - static_cast<int32_t>(pos_deg_x10);
    const int32_t p = (error * 12) / 10;

    integrator_x10 = clamp_i16(
        static_cast<int16_t>(integrator_x10 + static_cast<int16_t>(error / 20)),
        -300,
        300);

    int32_t out = 500 + p + integrator_x10;
    if (out < 0) {
        out = 0;
    }
    if (out > 1000) {
        out = 1000;
    }
    return static_cast<uint16_t>(out);
}

void run_vvt_control(const ems::drv::CkpSnapshot& snap,
                     const ems::drv::SensorData& s) noexcept {
    if (snap.phase_A != g.phase_prev) {
        g.phase_prev = snap.phase_A;
        g.vvt_last_phase_toggle_ms = g.time_ms;
    }

    // `calc_cam_pos_est_x10` é só o ângulo do virabrequim dentro do ciclo (dente de serra de
    // 0..354° a cada volta), não uma posição de came medida. Usá-lo como realimentação dava
    // erro dominado pelo dente do instante do tick e duty pseudoaleatório no solenoide. Sem
    // sensor de fase de came medido (kVvtFeedbackMeasured), o VVT fica em repouso (duty 0).
    const bool confirmed = kVvtFeedbackMeasured &&
        (snap.state == ems::drv::SyncState::FULL_SYNC) &&
        ((g.time_ms - g.vvt_last_phase_toggle_ms) <= kVvtConfirmTimeoutMs);

    if (!confirmed) {
        g.vvt_esc_duty_x10 = 0u;
        g.vvt_adm_duty_x10 = 0u;
        g.vvt_esc_integrator_x10 = 0;
        g.vvt_adm_integrator_x10 = 0;
        ems::hal::tim4_set_duty(0u, 0u);
        ems::hal::tim4_set_duty(1u, 0u);
        return;
    }

    const uint16_t pos_deg_x10 = calc_cam_pos_est_x10(snap);
    const int16_t target_esc = lookup_vvt_target(kVvtEscTargetDegX10, snap.rpm_x10, s.map_bar_x1000);
    const int16_t target_adm = lookup_vvt_target(kVvtAdmTargetDegX10, snap.rpm_x10, s.map_bar_x1000);

    g.vvt_esc_duty_x10 = run_vvt_pid(target_esc, pos_deg_x10, g.vvt_esc_integrator_x10);
    g.vvt_adm_duty_x10 = run_vvt_pid(target_adm, pos_deg_x10, g.vvt_adm_integrator_x10);

    ems::hal::tim4_set_duty(0u, g.vvt_esc_duty_x10);
    ems::hal::tim4_set_duty(1u, g.vvt_adm_duty_x10);
}

constexpr uint8_t kFanCltFaultBit =
    static_cast<uint8_t>(1u << static_cast<uint8_t>(ems::drv::SensorId::CLT));

void run_fan_control(int16_t clt_x10, bool clt_fault) noexcept {
    // CLT em falha é substituído por 90 °C (< liga): ventoinha ligada por segurança.
    if (clt_fault) {
        if (!g.fan_on) { set_fan(true); }
        return;
    }
    if (!g.fan_on && clt_x10 >= kFanOnDegCX10) {
        set_fan(true);
    } else if (g.fan_on && clt_x10 <= kFanOffDegCX10) {
        set_fan(false);
    }
}

void run_pump_control(uint32_t rpm_x10) noexcept {
    if (!g.key_on) {
        set_pump(false);
        g.rpm_zero_since_ms = g.time_ms;
        return;
    }

    if ((g.time_ms - g.key_on_ms) < kPumpPrimeMs) {
        set_pump(true);
        return;
    }

    if (rpm_x10 > 0u) {
        set_pump(true);
        g.rpm_zero_since_ms = g.time_ms;
        return;
    }

    if ((g.time_ms - g.rpm_zero_since_ms) >= kPumpOffDelayMs) {
        set_pump(false);
    } else {
        set_pump(true);
    }
}

void reset_state() noexcept {
    g = AuxState{};
}

}  // namespace

namespace ems::engine {

uint16_t auxiliaries_idle_target_rpm_x10(int16_t clt_x10) noexcept {
    return iac_target_rpm_x10(clt_x10);
}

void auxiliaries_pins_safe_early() noexcept {
    // Nível baixo no registrador de saída ANTES de virar saída: sem pulso no relé.
    EMS_AUX_RELAY_RCC_EN();
    EMS_AUX_RELAY_BSRR = (kFanBit << 16u) | (kPumpBit << 16u);
    EMS_AUX_RELAY_MODER =
        (EMS_AUX_RELAY_MODER & ~(3u << (kFanPin * 2u))) | (1u << (kFanPin * 2u));
    EMS_AUX_RELAY_MODER =
        (EMS_AUX_RELAY_MODER & ~(3u << (kPumpPin * 2u))) | (1u << (kPumpPin * 2u));
}

void auxiliaries_init() noexcept {
    reset_state();

    const ems::drv::CkpSnapshot snap = ems::drv::ckp_snapshot();
    g.phase_prev = snap.phase_A;

    // NÃO inicializar o TIM3 aqui: ele é dedicado à injeção (OC em PC6-9).
    // O motor EWG (wastegate) usa o TIM2_CH3/PB10 via ewg_driver. Antes, este
    // um init de PWM no TIM3 (já removido) reescrevia o ARR dele e quebrava o timing dos injetores.
    ems::hal::tim4_pwm_init(kAuxTim4PwmHz);   // TIM4: VVT (CH1 exhaust, CH2 intake)
    ems::hal::tim4_set_duty(0u, 0u);
    ems::hal::tim4_set_duty(1u, 0u);

    EMS_AUX_RELAY_RCC_EN();
    EMS_AUX_RELAY_MODER =
        (EMS_AUX_RELAY_MODER & ~(3u << (kFanPin * 2u))) | (1u << (kFanPin * 2u));
    EMS_AUX_RELAY_MODER =
        (EMS_AUX_RELAY_MODER & ~(3u << (kPumpPin * 2u))) | (1u << (kPumpPin * 2u));

    set_fan(false);
    set_pump(false);
}

void auxiliaries_set_key_on(bool key_on) noexcept {
    if (key_on && !g.key_on) {
        g.key_on = true;
        g.key_on_ms = g.time_ms;
        g.rpm_zero_since_ms = g.time_ms;
        return;
    }

    if (!key_on && g.key_on) {
        g.key_on = false;
        g.key_on_ms = 0u;
        g.rpm_zero_since_ms = g.time_ms;
        set_pump(false);
    }
}

void auxiliaries_tick_10ms() noexcept {
    g.time_ms += kTick10ms;

    // Teste de saídas em bancada é dono de VVT/fan/pump — só o relógio corre.
    if (output_test_active()) { return; }

    const ems::drv::CkpSnapshot snap = ems::drv::ckp_snapshot();
    const ems::drv::SensorData s = ems::drv::sensors_get();  // cópia atômica

    run_vvt_control(snap, s);
    run_fan_control(s.clt_degc_x10, (s.fault_bits & kFanCltFaultBit) != 0u);
    run_pump_control(snap.rpm_x10);
}

void auxiliaries_tick_20ms() noexcept {
    if (output_test_active()) { return; }

    const ems::drv::CkpSnapshot snap = ems::drv::ckp_snapshot();
    const ems::drv::SensorData s = ems::drv::sensors_get();  // cópia atômica

    run_wastegate_control(snap, s);
    run_fan_control(s.clt_degc_x10, (s.fault_bits & kFanCltFaultBit) != 0u);
    run_pump_control(snap.rpm_x10);
}

void auxiliaries_force_pump(bool on) noexcept { set_pump(on); }
void auxiliaries_force_fan(bool on) noexcept { set_fan(on); }

bool auxiliaries_fan_on() noexcept { return g.fan_on; }

uint16_t auxiliaries_ewg_position_demand_x10() noexcept {
    return g.ewg_position_demand_x10;
}

#if defined(EMS_HOST_TEST)
void auxiliaries_test_reset() noexcept {
    auxiliaries_init();
}

uint16_t auxiliaries_test_get_wg_duty() noexcept {
    return g.wg_duty_x10;
}

uint16_t auxiliaries_test_get_vvt_esc_duty() noexcept {
    return g.vvt_esc_duty_x10;
}

uint16_t auxiliaries_test_get_vvt_adm_duty() noexcept {
    return g.vvt_adm_duty_x10;
}

void auxiliaries_test_run_fan(int16_t clt_x10, bool clt_fault) noexcept {
    run_fan_control(clt_x10, clt_fault);
}
bool auxiliaries_test_get_fan_state() noexcept {
    return g.fan_on;
}

bool auxiliaries_test_get_pump_state() noexcept {
    return g.pump_on;
}

bool auxiliaries_test_get_wg_failsafe() noexcept {
    return g.wg_failsafe;
}
#endif

}  // namespace ems::engine
