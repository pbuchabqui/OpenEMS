#include "engine/fuel_calc.h"
#include "engine/calibration.h"
#include "engine/constants.h"
#include "engine/engine_config.h"
#include "engine/math_utils.h"
#include "engine/table3d.h"

#include <cstdint>
#include <cassert>

#ifndef NDEBUG
#define ASSERT_VALID_RPM_X10(rpm) assert((rpm) <= 200000)
#define ASSERT_VALID_MAP_KPA(map) assert((map) >= 10 && (map) <= 300)
#define ASSERT_VALID_TEMP_X10(temp) assert((temp) >= -400 && (temp) <= 1500)
#define ASSERT_VALID_VE(ve) assert((ve) <= 255)
#define ASSERT_VALID_VOLTAGE_MV(v) assert((v) >= 6000 && (v) <= 18000)
#else
#define ASSERT_VALID_RPM_X10(rpm) ((void)0)
#define ASSERT_VALID_MAP_KPA(map) ((void)0)
#define ASSERT_VALID_TEMP_X10(temp) ((void)0)
#define ASSERT_VALID_VE(ve) ((void)0)
#define ASSERT_VALID_VOLTAGE_MV(v) ((void)0)
#endif

namespace {

using ems::engine::clamp_i16;
using ems::engine::clamp_u16;
using ems::engine::interp_u16_8pt;

constexpr uint8_t kCorrPoints = ems::engine::kCorrectionTableSize;

using ems::engine::clamp_iat_kelvin_x10;
using ems::engine::cfg::kIatDensityRefKelvinX10;

uint32_t isqrt_u32(uint32_t x) noexcept {
    if (x == 0u) {
        return 0u;
    }
    uint32_t res = 0u;
    uint32_t bit = 1u << 30;  // maior potência de 4 que cabe em uint32_t
    while (bit > x) {
        bit >>= 2u;
    }
    while (bit != 0u) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1u) + bit;
        } else {
            res >>= 1u;
        }
        bit >>= 2u;
    }
    return res;
}

uint16_t g_ae_decay_ms = 0u;
int32_t g_ae_pulse_us = 0;
uint16_t g_ae_taper_ms = 0u;   // P3: taper do instante do disparo (não o corrente no decaimento)
bool g_ae_stft_freeze = false;
constexpr uint16_t kAePeriodMs = 2u;
constexpr uint16_t kAeTaperLegacyTicksMax = 64u;

bool g_decel_cut = false;
// Referência barométrica: inicializada com map_ref estático, atualizada no key-on
static uint16_t g_baro_bar_x100 = ems::engine::cfg::kMapRefBarX100;
uint16_t interp_u16_4pt_u16x(const uint16_t* x_axis,
                             const uint16_t* table,
                             uint16_t x) noexcept {
    return ems::engine::interp_8pt<uint16_t, uint16_t>(
        x_axis, table, ems::engine::kAeRateTableSize, x);
}

uint8_t clt_bucket(int16_t clt_x10) noexcept {
    for (uint8_t i = 0u; i < (kCorrPoints - 1u); ++i) {
        if (clt_x10 < ems::engine::ae_clt_corr_axis_x10[i + 1u]) {
            return i;
        }
    }
    return static_cast<uint8_t>(kCorrPoints - 1u);
}

}  // namespace

namespace ems::engine {

void fuel_ae_reset() noexcept {
    g_ae_decay_ms = 0u;
    g_ae_pulse_us = 0;
    g_ae_taper_ms = 0u;
    g_ae_stft_freeze = false;
}

void fuel_ae_apply_taper_raw(uint16_t raw) noexcept {
    if (raw == 0u) {
        raw = 1u;
    }
    if (raw <= kAeTaperLegacyTicksMax) {
        ae_taper_ms = static_cast<uint16_t>(raw * kAePeriodMs);
    } else {
        ae_taper_ms = raw;
    }
}

// Latch: o AE roda a cada 2 ms e o STFT a cada 100 ms. Antes a flag era `ae_pw_us > 0` do ÚLTIMO tick, então
// um enriquecimento nos primeiros ~98 ms da janela se perdia (o pico rico entrava no integrador como erro de
// mistura). Agora qualquer pulso positivo trava a flag até o STFT consumi-la (fuel_ae_stft_freeze_clear, chamado
// logo depois de cada atualização do STFT) ou até fuel_ae_reset. `ae_pw_us <= 0` não limpa.
void fuel_ae_notify_pulse(int32_t ae_pw_us) noexcept {
    // FUEL-6: qualquer pulso AE (incl. negativo de tip-out/DE) congela o STFT.
    // Antes só positivo: DE a 3–5%/s gerava AE negativo sem freeze nem hold-off →
    // λ lia lean → STFT integrava positivo durante o DE (cauda rica/oscilação).
    if (ae_pw_us != 0) { g_ae_stft_freeze = true; }
}

bool fuel_ae_stft_freeze_active() noexcept {
    return g_ae_stft_freeze;
}

void fuel_ae_stft_freeze_clear() noexcept {
    g_ae_stft_freeze = false;
}

uint8_t get_ve(uint32_t rpm_x10, uint16_t map_bar_x100) noexcept {
    ASSERT_VALID_RPM_X10(rpm_x10);
    ASSERT_VALID_MAP_KPA(map_bar_x100);
    return table3d_lookup_u8(ve_table, kRpmAxisX10, kLoadAxisBarX100, rpm_x10, map_bar_x100);
}

uint8_t get_ve_prepared(const Table2dLookup& lookup) noexcept {
    return table3d_lookup_u8_prepared(ve_table, lookup);
}

uint16_t get_lambda_target_x1000(uint32_t rpm_x10, uint16_t map_bar_x100) noexcept {
    ASSERT_VALID_RPM_X10(rpm_x10);
    ASSERT_VALID_MAP_KPA(map_bar_x100);

    const int16_t target = table3d_lookup_s16(
        lambda_target_table_x1000, kRpmAxisX10, kLoadAxisBarX100, rpm_x10, map_bar_x100);
    return static_cast<uint16_t>(clamp_i16(target, 650, 1200));
}

uint16_t get_lambda_target_x1000_prepared(const Table2dLookup& lookup) noexcept {
    const int16_t target = table3d_lookup_s16_prepared(lambda_target_table_x1000, lookup);
    return static_cast<uint16_t>(clamp_i16(target, 650, 1200));
}

uint32_t calc_req_fuel_us(uint16_t displacement_cc,
                          uint8_t cylinders,
                          uint16_t injector_flow_cc_min,
                          uint16_t stoich_afr_x100) noexcept {
    if (displacement_cc == 0u || cylinders == 0u ||
        injector_flow_cc_min == 0u || stoich_afr_x100 == 0u) {
        return 0u;
    }

    // REQ_FUEL @ P_ref/T_ref de kAirDensityMgPerCcX1000 (1 atm ≈ 1.013 bar,
    // 25°C — não 1.00 bar exatos: ρ=P/(R·T), R=287.05, confere com 101325 Pa,
    // não 100000 Pa), 100% VE, lambda 1.00:
    // air/cyl = (displacement / cylinders) * air_density
    // fuel/cyl = air/cyl / stoich_afr
    // pulse = fuel/cyl / injector_mass_flow
    const uint64_t num = static_cast<uint64_t>(displacement_cc) *
                         cfg::kAirDensityMgPerCcX1000 *
                         100u *
                         60000000u;
    const uint64_t den = static_cast<uint64_t>(cylinders) *
                         stoich_afr_x100 *
                         injector_flow_cc_min *
                         cfg::kFuelDensityMgPerCc *
                         1000u;
    uint32_t req = static_cast<uint32_t>(num / den);
    if (req > 50000u) {
        req = 50000u;
    }
    return req;
}

// Runtime stoichiometric AFR from a flex-fuel sensor (0 = use the configured
// value). Kept apart from g_eng_cfg so it never ends up burned into page 0.
static uint16_t g_stoich_override_x100 = 0u;

void fuel_set_stoich_override_x100(uint16_t afr_x100) noexcept {
    g_stoich_override_x100 = afr_x100;
}

uint32_t default_req_fuel_us() noexcept {
    return calc_req_fuel_us(cfg::g_eng_cfg.displacement_cc,
                            cfg::kCylinderCount,
                            cfg::g_eng_cfg.injector_flow_cc_min,
                            (g_stoich_override_x100 != 0u) ? g_stoich_override_x100
                                                           : cfg::g_eng_cfg.stoich_afr_x100);
}

uint16_t corr_clt(int16_t clt_x10) noexcept {
    ASSERT_VALID_TEMP_X10(clt_x10);
    return interp_u16_8pt(clt_corr_axis_x10, clt_corr_x256, kCorrPoints, clt_x10);
}

uint16_t corr_iat(int16_t iat_x10) noexcept {
    ASSERT_VALID_TEMP_X10(iat_x10);
    return interp_u16_8pt(iat_corr_axis_x10, iat_corr_x256, kCorrPoints, iat_x10);
}

// Densidade do ar por lei dos gases ideais (ρ ∝ 1/T a P constante): fator Q8
// = T_ref/T_iat. Diferente de corr_iat (que hoje é só margem de proteção
// calibrável — ver comentário em calibration.cpp), este termo é física pura,
// sem tabela, e entra no cálculo BASE (junto com MAP/baro), não como
// correção tardia. T_ref e o clamp de Kelvin são compartilhados com
// map_estimator.cpp — ver cfg::kIatDensityRefKelvinX10 (engine_config.h) e
// clamp_iat_kelvin_x10 (math_utils.h).
uint16_t corr_iat_density_q8(int16_t iat_x10) noexcept {
    ASSERT_VALID_TEMP_X10(iat_x10);
    const int32_t iat_k_x10 = clamp_iat_kelvin_x10(iat_x10);
    return static_cast<uint16_t>((kIatDensityRefKelvinX10 * 256) / iat_k_x10);
}

uint16_t corr_vbatt(uint16_t vbatt_mv) noexcept {
    ASSERT_VALID_VOLTAGE_MV(vbatt_mv);
    // Clamp ao range da tabela vbatt_corr_axis_mv [9000, 16000] mV.
    // Abaixo de 9V: usa dead-time máximo da tabela (injetor mais lento).
    // Acima de 16V: usa dead-time mínimo (tensão de carga alta).
    // Range do assert (6–18V) é mais amplo para aceitar leituras de sensor
    // ruidosas sem assert falso; o clamp garante interpolação dentro da tabela.
    const uint16_t v = clamp_u16(vbatt_mv,
                                  vbatt_corr_axis_mv[0],
                                  vbatt_corr_axis_mv[kCorrPoints - 1u]);
    return interp_u16_8pt_u16x(vbatt_corr_axis_mv, injector_dead_time_us, kCorrPoints, v);
}

uint32_t apply_injector_scurve(uint32_t pw_us) noexcept {
    if (pw_us == 0u) {
        return 0u;
    }
    // The table is the injector's delivery efficiency vs the electrical
    // opening (flow time) it is commanded. Solve cmd x eff(cmd) = pw_us: the
    // efficiency must be read at the commanded opening, not at pw_us, so one
    // refinement step follows the first estimate (the curve is smooth).
    auto eff_q8 = [](uint32_t t_us) noexcept {
        const uint16_t t = static_cast<uint16_t>(t_us > 65535u ? 65535u : t_us);
        return ems::engine::interp_u16_8pt_u16x(
            injector_scurve_pw_axis_us, injector_scurve_corr_q8, kCorrPoints, t);
    };
    uint32_t cmd = pw_us;
    for (uint8_t i = 0u; i < 2u; ++i) {
        const uint16_t corr_q8 = eff_q8(cmd);
        if (corr_q8 == 0u) {
            return pw_us;  // tabela mal calibrada — não divide por zero, sem correção
        }
        const uint64_t c = (static_cast<uint64_t>(pw_us) * 256u + corr_q8 / 2u) / corr_q8;
        cmd = static_cast<uint32_t>(c > 200000u ? 200000u : c);
    }
    return cmd;
}

// Injector 2-slope (modelo rusEFI): o fluxo pedido assume vazão linear (slope principal).
// Abaixo do breakpoint o bico rende só r = rate_q8/256 dessa vazão → tempo comandado = net/r
// nessa região e net + t_break·(1−r) acima (contínuo em net_break = r·t_break). rate_q8 = 0
// desliga. Vale para UMA abertura: o chamador passa o fluxo de cada abertura (em presync são
// duas por ciclo e cada uma pode cair abaixo do breakpoint mesmo com o total acima).
uint32_t apply_injector_two_slope(uint32_t net_us) noexcept {
    const uint16_t r_q8 = inj_small_pulse_rate_q8;
    const uint32_t t_break = inj_small_pulse_break_us;
    if (net_us == 0u || r_q8 == 0u || r_q8 >= 256u || t_break == 0u) {
        return net_us;
    }
    const uint64_t net_break = (static_cast<uint64_t>(t_break) * r_q8) / 256u;
    uint64_t t = net_us;
    if (t < net_break) {
        t = (t * 256u) / r_q8;
    } else {
        t += (static_cast<uint64_t>(t_break) * (256u - r_q8)) / 256u;
    }
    return static_cast<uint32_t>(t > 200000u ? 200000u : t);
}

uint32_t apply_delta_p_compensation(uint32_t pw_us,
                                    uint16_t fuel_press_bar_x1000,
                                    uint16_t map_bar_x100) noexcept {
    // Injector flow ∝ √ΔP across the nozzle; its flow rating holds at
    // ΔP = fuel_press_nominal_bar_x1000. ΔP_actual = rail (gauge) + baro − MAP.
    //   PW ×= √(ΔP_rated / ΔP_actual)
    // A MAP-referenced regulator keeps ΔP constant → factor 1 at any load.
    // fuel_press_bar_x1000 = 0 means "no valid reading" (sensor absent or
    // faulted — the caller passes 0): no correction.
    if (pw_us == 0u || fuel_press_bar_x1000 == 0u || fuel_press_nominal_bar_x1000 == 0u) {
        return pw_us;
    }
    int32_t dp_actual = static_cast<int32_t>(fuel_press_bar_x1000) +
                        (static_cast<int32_t>(g_baro_bar_x100) - static_cast<int32_t>(map_bar_x100)) * 10;
    // Floor 0.5 bar: a lower reading is a sensor/pump fault, not physics —
    // limit the enrichment to √(rated/0.5) instead of dividing by ~0.
    if (dp_actual < 500) { dp_actual = 500; }
    const uint32_t ratio_q16 = static_cast<uint32_t>(
        (static_cast<uint64_t>(fuel_press_nominal_bar_x1000) << 16) / static_cast<uint32_t>(dp_actual));
    const uint32_t sqrt_factor_q8 = isqrt_u32(ratio_q16);   // √(ratio)·256
    const uint64_t pw_corrected = (static_cast<uint64_t>(pw_us) * sqrt_factor_q8 + 128u) / 256u;
    return static_cast<uint32_t>(pw_corrected > 200000u ? 200000u : pw_corrected);
}

uint32_t calc_final_pw_us(uint32_t base_pw_us,
                          uint16_t corr_clt_x256,
                          uint16_t corr_iat_x256,
                          uint16_t dead_time_us) noexcept {
    if (base_pw_us == 0u) {
        return 0u;
    }
    // Clamp Q8 corrections to [0.25× .. 2.0×] so corrupt page-5 cal cannot
    // wrap the product / cast. Matches practical enrichment range.
    constexpr uint16_t kCorrMinQ8 = 64u;
    constexpr uint16_t kCorrMaxQ8 = 512u;
    constexpr uint32_t kMaxFinalPwUs = 100000u;  // 100 ms — same cap as base path
    const uint16_t c_clt = (corr_clt_x256 < kCorrMinQ8) ? kCorrMinQ8
                         : (corr_clt_x256 > kCorrMaxQ8) ? kCorrMaxQ8 : corr_clt_x256;
    const uint16_t c_iat = (corr_iat_x256 < kCorrMinQ8) ? kCorrMinQ8
                         : (corr_iat_x256 > kCorrMaxQ8) ? kCorrMaxQ8 : corr_iat_x256;
    const uint64_t num = static_cast<uint64_t>(base_pw_us) * c_clt * c_iat;
    const uint64_t corrected = num / (256u * 256u);
    // A correção de 2 inclinações do bico saiu daqui: ela vale por ABERTURA e é aplicada em
    // apply_injector_two_slope(), no fim do pipeline (engine_calc), junto com a curva S.
    const uint64_t total = corrected + static_cast<uint64_t>(dead_time_us);
    if (total > kMaxFinalPwUs) { return kMaxFinalPwUs; }
    return static_cast<uint32_t>(total);
}

uint32_t calc_fuel_pw_us_default_fast(uint8_t ve,
                                      uint16_t map_kpa_x10,
                                      uint16_t iat_density_q8,
                                      uint16_t lambda_target_x1000,
                                      int16_t trim_pct_x10,
                                      uint16_t corr_clt_x256,
                                      uint16_t corr_iat_x256,
                                      uint16_t dead_time_us) noexcept {
    uint32_t base_pw_us = 0u;
    if (ve != 0u) {
        // Speed-density: cylinder air ∝ VE × MAP / P_ref × T_ref / T_iat, with
        // P_ref = 101.325 kPa, T_ref = 298 K — the state of
        // kAirDensityMgPerCcX1000 that REQ_FUEL is computed at. Barometric
        // pressure does not enter: at a given MAP the cylinder holds the same
        // air whatever the altitude (old MAP/baro added +18 % at 0.85 bar).
        // map_kpa_x10 is 0.1 kPa; above the sensor range it is NOT cut to 0.
        const uint32_t req_fuel_us = default_req_fuel_us();
        const uint64_t num = static_cast<uint64_t>(req_fuel_us) *
                             static_cast<uint64_t>(ve) *
                             static_cast<uint64_t>(map_kpa_x10) * 100u;
        uint64_t pw = (num + 100u * 101325u / 2u) / (100u * 101325u);
        // Termo físico de densidade do ar (ideal gas, T_ref/T_iat — ver
        // corr_iat_density_q8). Multiplicado aqui, junto com MAP/P_ref, porque
        // é propriedade de densidade do ar (base física), não uma correção
        // de calibração tardia como corr_clt_x256/corr_iat_x256 abaixo.
        // iat_density_q8=0 (chamador não forneceu) → neutro, sem alterar PW.
        const uint16_t dens_q8 = (iat_density_q8 != 0u) ? iat_density_q8 : 256u;
        pw = (pw * dens_q8) / 256u;
        base_pw_us = static_cast<uint32_t>(pw > 100000u ? 100000u : pw);
    }

    uint32_t lambda_pw_us = 0u;
    if (base_pw_us != 0u &&
        lambda_target_x1000 >= 650u &&
        lambda_target_x1000 <= 1200u) {
        lambda_pw_us = (base_pw_us * 1000u) / lambda_target_x1000;
        if (lambda_pw_us > 100000u) {
            lambda_pw_us = 100000u;
        }
    }

    uint32_t trimmed_pw_us = 0u;
    if (lambda_pw_us != 0u) {
        const int16_t trim = clamp_i16(trim_pct_x10, -500, 500);
        const int32_t mult_x1000 = 1000 + static_cast<int32_t>(trim);
        if (mult_x1000 > 0) {
            trimmed_pw_us = (lambda_pw_us * static_cast<uint32_t>(mult_x1000)) / 1000u;
            if (trimmed_pw_us > 100000u) {
                trimmed_pw_us = 100000u;
            }
        }
    }

    if (trimmed_pw_us == 0u) {
        return 0u;
    }
    return calc_final_pw_us(trimmed_pw_us, corr_clt_x256, corr_iat_x256, dead_time_us);
}

uint32_t inj_cycle_pw_us(uint32_t flow_us, uint16_t dead_time_us,
                         uint8_t squirts) noexcept {
    if (flow_us == 0u) {
        return 0u;
    }
    const uint8_t n = (squirts < 1u) ? 1u : squirts;
    const uint64_t total = static_cast<uint64_t>(flow_us)
                         + static_cast<uint64_t>(dead_time_us) * n;
    constexpr uint32_t kMaxFinalPwUs = 100000u;
    if (total > kMaxFinalPwUs) { return kMaxFinalPwUs; }
    return static_cast<uint32_t>(total);
}

uint32_t inj_pulse_pw_us(uint32_t flow_us, uint16_t dead_time_us,
                         uint8_t squirts) noexcept {
    const uint32_t cycle = inj_cycle_pw_us(flow_us, dead_time_us, squirts);
    if (cycle == 0u) {
        return 0u;
    }
    const uint8_t n = (squirts < 1u) ? 1u : squirts;
    return cycle / n;
}

int32_t calc_ae_pw_from_tpsdot(int16_t tpsdot_x10, int16_t clt_x10) noexcept {
    const int16_t thr = static_cast<int16_t>(ae_tpsdot_threshold_x10);
    // P3: abs em int32 — negar -32768 em int16 é UB (wrap). O estimador clampa ±1000,
    // mas callers/testes diretos podem passar o extremo.
    const int32_t abs_dot = (tpsdot_x10 >= 0) ? static_cast<int32_t>(tpsdot_x10)
                                              : -static_cast<int32_t>(tpsdot_x10);
    const bool tip_in  = (tpsdot_x10 > thr);
    const bool tip_out = (tpsdot_x10 < -thr);

    const uint16_t taper_ms = (ae_taper_ms == 0u) ? kAePeriodMs : ae_taper_ms;

    if (tip_in || tip_out) {
        const uint8_t b = clt_bucket(clt_x10);
        const uint16_t tpsdot_u16 = static_cast<uint16_t>(
            abs_dot > 1000 ? 1000 : abs_dot);
        // Tip-out uses its own table when one is calibrated (any non-zero entry); with the
        // table left at zero it keeps the old behaviour: half of the tip-in adder.
        bool de_table = false;
        if (tip_out) {
            for (uint8_t i = 0u; i < kAeRateTableSize; ++i) {
                if (ae_de_pw_us[i] != 0u) {
                    de_table = true;
                    break;
                }
            }
        }
        const uint16_t* const pw_table = de_table ? ae_de_pw_us : ae_pw_adder_us;
        const uint16_t base_pw_us =
            interp_u16_4pt_u16x(ae_tpsdot_axis_x10, pw_table, tpsdot_u16);
        // int64: base_pw (u16) × sens (u16) estoura int32 com uma calibração corrompida.
        int64_t pulse64 =
            (static_cast<int64_t>(base_pw_us) * static_cast<int64_t>(ae_clt_sens[b])) / 8;
        if (pulse64 > 1000000) { pulse64 = 1000000; }
        int32_t pulse = static_cast<int32_t>(pulse64);
        if (pulse > static_cast<int32_t>(ae_max_pw_us)) {
            pulse = static_cast<int32_t>(ae_max_pw_us);
        }
        if (tip_out) {
            pulse = de_table ? -pulse : -(pulse / 2);
        }
        g_ae_pulse_us = pulse;
        g_ae_decay_ms = taper_ms;
        g_ae_taper_ms = taper_ms;   // P3: guarda o taper do disparo
        return g_ae_pulse_us;
    }

    if (g_ae_decay_ms > 0u) {
        if (g_ae_decay_ms > kAePeriodMs) {
            g_ae_decay_ms = static_cast<uint16_t>(g_ae_decay_ms - kAePeriodMs);
        } else {
            g_ae_decay_ms = 0u;
        }
        // P3: divide pelo taper do disparo, não pelo corrente — encurtar ae_taper_ms
        // a meio do decaimento dava fator >1 (pulso maior que o latch).
        const uint16_t taper0 = (g_ae_taper_ms == 0u) ? kAePeriodMs : g_ae_taper_ms;
        return (g_ae_pulse_us * static_cast<int32_t>(g_ae_decay_ms)) /
               static_cast<int32_t>(taper0);
    }

    g_ae_pulse_us = 0;
    return 0;
}

// ── Compensação barométrica (MS42 TI_FAC_ALTI) ───────────────────────────────

void fuel_set_baro_bar_x100(uint16_t baro) noexcept {
    // Clamp: aceita apenas valores plausíveis de pressão barométrica
    // 70 = 700 mbar (≈5000m altitude) … 110 = 1100 mbar (abaixo do nível do mar)
    if (baro < 70u || baro > 110u) { return; }
    g_baro_bar_x100 = baro;
}

uint16_t fuel_get_baro_bar_x100() noexcept {
    return g_baro_bar_x100;
}

// ── Corte de combustível na desaceleração (MS42 TI_PUR) ──────────────────────

// Contexto extra do DFCO (setters — a assinatura do update fica estável).
namespace {
uint16_t g_dfco_map_bar_x100   = 0u;
uint8_t  g_dfco_gear           = 0u;
bool     g_dfco_gear_seen      = false;
bool     g_dfco_gear_changed   = false;  // já houve ≥1 troca (valida timestamp)
uint32_t g_dfco_gear_change_ms = 0u;
uint32_t g_dfco_now_ms         = 0u;
bool     g_dfco_just_entered   = false;
constexpr int16_t kDfcoEntryCltAxisX10[kDashpotCurvePts] = {-200, 200, 600, 1000};

// DFCO entry rpm: the base calibration plus, when any delta is set, the CLT-shaped shift.
// Never below the exit rpm.
uint32_t dfco_entry_rpm_x10(int16_t clt_x10) noexcept {
    bool shaped = false;
    for (uint8_t i = 0u; i < kDashpotCurvePts; ++i) {
        if (decel_entry_delta_rpm_x10[i] != 0) {
            shaped = true;
            break;
        }
    }
    int32_t entry = static_cast<int32_t>(decel_cut_entry_rpm_x10);
    if (shaped) {
        entry += interp_i16_8pt(kDfcoEntryCltAxisX10, decel_entry_delta_rpm_x10,
                                kDashpotCurvePts, clt_x10);
    }
    if (entry < 0) {
        entry = 0;
    }
    if (entry < static_cast<int32_t>(decel_cut_exit_rpm_x10)) {
        entry = static_cast<int32_t>(decel_cut_exit_rpm_x10);
    }
    return static_cast<uint32_t>(entry);
}

uint16_t g_dfco_ramp_elapsed_ms = 0u;
bool     g_dfco_ramp_active    = false;
constexpr uint16_t kDfcoMapExitHystBarX100 = 5u;

void dfco_start_ramp_on_exit() noexcept {
    if (decel_cut_ramp_ms == 0u) {
        g_dfco_ramp_active = false;
        g_dfco_ramp_elapsed_ms = 0u;
        return;
    }
    g_dfco_ramp_active = true;
    g_dfco_ramp_elapsed_ms = 0u;
}
}  // namespace

void fuel_decel_cut_notify_map(uint16_t map_bar_x100) noexcept {
    g_dfco_map_bar_x100 = map_bar_x100;
}

namespace { constexpr int16_t kDfcoCltExitHystX10 = 50; }   // 5,0 °C
// FUEL-5: histerese de TPS na saída do DFCO. Entrada ≤ threshold (0,5%); saída só
// acima de threshold + 1,0% — antes usava o mesmo limiar e o pedal a pairar na
// fronteira entrava/saía a cada tick, reiniciando a rampa (solavancos).
namespace { constexpr uint16_t kDfcoTpsExitHystX10 = 10u; }  // 1,0 %

void fuel_decel_cut_notify_time(uint32_t now_ms) noexcept {
    g_dfco_now_ms = now_ms;
}

void fuel_decel_cut_notify_gear(uint8_t gear, uint32_t now_ms) noexcept {
    g_dfco_now_ms = now_ms;
    if (!g_dfco_gear_seen) {
        g_dfco_gear_seen = true;
        g_dfco_gear = gear;
        return;
    }
    if (gear != g_dfco_gear) {
        g_dfco_gear = gear;
        g_dfco_gear_changed = true;
        g_dfco_gear_change_ms = now_ms;
        // Troca de marcha derruba um corte activo (anti-jerk na transmissão).
        if (decel_cut_gear_inhibit_ms10 != 0u && g_decel_cut) {
            g_decel_cut = false;
            dfco_start_ramp_on_exit();
        }
    }
}

bool fuel_decel_cut_update(uint32_t rpm_x10,
                           uint16_t tps_pct_x10,
                           int16_t clt_x10) noexcept {
    g_dfco_just_entered = false;
    const bool throttle_closed = tps_pct_x10 <= decel_cut_tps_threshold_x10;
    const bool engine_warm     = clt_x10 >= decel_cut_min_clt_x10;
    // Gate de MAP: só corta com vácuo real (carga baixa de facto). 0 = off.
    const bool map_ok = (decel_cut_map_max_bar_x100 == 0u) ||
                        (g_dfco_map_bar_x100 <= decel_cut_map_max_bar_x100);
    // Inibição pós-troca de marcha (aritmética circular de uint32 em ms).
    const uint32_t inhibit_ms =
        static_cast<uint32_t>(decel_cut_gear_inhibit_ms10) * 10u;
    const bool shift_inhibit = (inhibit_ms != 0u) && g_dfco_gear_changed &&
        ((g_dfco_now_ms - g_dfco_gear_change_ms) < inhibit_ms);

    if (!g_decel_cut) {
        if (throttle_closed && engine_warm && map_ok && !shift_inhibit &&
            rpm_x10 >= dfco_entry_rpm_x10(clt_x10)) {
            g_decel_cut = true;
            g_dfco_just_entered = true;
            g_dfco_ramp_active = false;
            g_dfco_ramp_elapsed_ms = 0u;
        }
    } else {
        const bool map_exit = (decel_cut_map_max_bar_x100 != 0u) &&
            (g_dfco_map_bar_x100 >
             static_cast<uint16_t>(decel_cut_map_max_bar_x100 +
                                   kDfcoMapExitHystBarX100));
        // Saída por motor frio com histerese de 5 °C: com o mesmo limiar da entrada, CLT oscilando na
        // fronteira fazia o DFCO entrar e sair a cada passo e reiniciar a rampa de retorno.
        const bool engine_cold_exit =
            clt_x10 < static_cast<int16_t>(decel_cut_min_clt_x10 - kDfcoCltExitHystX10);
        // FUEL-5: saída por TPS com histerese (não o mesmo limiar da entrada).
        const bool throttle_open_exit =
            tps_pct_x10 > static_cast<uint16_t>(decel_cut_tps_threshold_x10 + kDfcoTpsExitHystX10);
        if (throttle_open_exit || engine_cold_exit || rpm_x10 < decel_cut_exit_rpm_x10 || map_exit) {
            g_decel_cut = false;
            dfco_start_ramp_on_exit();
        }
    }
    return g_decel_cut;
}

uint8_t fuel_decel_cut_ramp_frac_q8() noexcept {
    if (!g_dfco_ramp_active || decel_cut_ramp_ms == 0u) {
        return 255u;
    }
    const uint32_t q = (static_cast<uint32_t>(g_dfco_ramp_elapsed_ms) * 255u) / decel_cut_ramp_ms;
    return static_cast<uint8_t>(q > 255u ? 255u : q);
}

namespace {
uint32_t g_pw_drop_prev = 0u;
bool     g_pw_drop_valid = false;
}  // namespace

uint32_t fuel_pw_limit_drop(uint32_t pw_us) noexcept {
    if (fuel_pw_drop_max_us == 0u || !g_pw_drop_valid) {
        g_pw_drop_prev = pw_us;
        g_pw_drop_valid = true;
        return pw_us;
    }
    if (pw_us < g_pw_drop_prev) {
        const uint32_t drop = g_pw_drop_prev - pw_us;
        if (drop > fuel_pw_drop_max_us) {
            pw_us = g_pw_drop_prev - fuel_pw_drop_max_us;
        }
    }
    g_pw_drop_prev = pw_us;
    return pw_us;
}

void fuel_pw_limit_drop_reset() noexcept {
    g_pw_drop_prev = 0u;
    g_pw_drop_valid = false;
}

bool fuel_decel_cut_just_entered() noexcept {
    return g_dfco_just_entered;
}

uint32_t fuel_decel_cut_ramp_pw(uint32_t flow_us, uint16_t dt_ms) noexcept {
    if (!g_dfco_ramp_active || decel_cut_ramp_ms == 0u || flow_us == 0u) {
        return flow_us;
    }
    uint16_t step = dt_ms;
    if (step == 0u) {
        step = 2u;
    }
    const uint32_t next =
        static_cast<uint32_t>(g_dfco_ramp_elapsed_ms) + step;
    if (next >= decel_cut_ramp_ms) {
        g_dfco_ramp_elapsed_ms = decel_cut_ramp_ms;
        g_dfco_ramp_active = false;
        return flow_us;
    }
    g_dfco_ramp_elapsed_ms = static_cast<uint16_t>(next);
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(flow_us) * g_dfco_ramp_elapsed_ms) /
        decel_cut_ramp_ms);
}

bool fuel_decel_cut_active() noexcept {
    return g_decel_cut;
}

void fuel_decel_cut_reset() noexcept {
    g_decel_cut = false;
    g_dfco_map_bar_x100 = 0u;
    g_dfco_gear_seen = false;
    g_dfco_gear_changed = false;
    g_dfco_gear_change_ms = 0u;
    g_dfco_now_ms = 0u;
    g_dfco_just_entered = false;
    g_dfco_ramp_elapsed_ms = 0u;
    g_dfco_ramp_active = false;
}

// ── Protecção de duty do injector (FOME #215) ────────────────────────────────
namespace {
uint16_t g_inj_duty_pct_x10 = 0u;
uint32_t g_inj_duty_over_ms = 0u;
bool     g_inj_duty_cut     = false;
}  // namespace

bool fuel_inj_duty_update(uint32_t pw_us, uint32_t rpm_x10,
                          uint16_t dt_ms) noexcept {
    // Duty vs ciclo de 720° (1 injecção/injector/ciclo, sequencial):
    // ciclo_us = 1.2e9 / rpm_x10 → duty%×10 = pw_us × rpm_x10 / 1.2e6.
    const uint64_t duty_x10 =
        (static_cast<uint64_t>(pw_us) * rpm_x10) / 1200000u;
    g_inj_duty_pct_x10 = static_cast<uint16_t>(duty_x10 > 65535u ? 65535u
                                                                 : duty_x10);
    const uint8_t max_pct = inj_duty_max_pct;
    if (max_pct == 0u || rpm_x10 == 0u) {
        g_inj_duty_cut = false;
        g_inj_duty_over_ms = 0u;
        return false;
    }
    const uint16_t limit_x10 = static_cast<uint16_t>(max_pct) * 10u;
    const uint32_t tol_ms = (inj_duty_tol_ms10 != 0u)
        ? static_cast<uint32_t>(inj_duty_tol_ms10) * 10u
        : 300u;  // habilitado sem tolerância explícita → 300 ms
    if (!g_inj_duty_cut) {
        if (g_inj_duty_pct_x10 > limit_x10) {
            g_inj_duty_over_ms += dt_ms;
            if (g_inj_duty_over_ms >= tol_ms) {
                g_inj_duty_cut = true;
            }
        } else {
            g_inj_duty_over_ms = 0u;
        }
    } else {
        // FOME: resume only below 20% duty so the driver must lift.
        const uint16_t resume_x10 =
            static_cast<uint16_t>(kInjDutyResumePct) * 10u;
        if (g_inj_duty_pct_x10 < resume_x10) {
            g_inj_duty_cut = false;
            g_inj_duty_over_ms = 0u;
        }
    }
    return g_inj_duty_cut;
}

bool fuel_inj_duty_cut_active() noexcept {
    return g_inj_duty_cut;
}

uint16_t fuel_inj_duty_pct_x10() noexcept {
    return g_inj_duty_pct_x10;
}

void fuel_inj_duty_reset() noexcept {
    g_inj_duty_pct_x10 = 0u;
    g_inj_duty_over_ms = 0u;
    g_inj_duty_cut = false;
}

// Bias fixo p/ converter o eixo CLT assinado (pode ser negativo, ex.
// arranque a frio <0°C) para o domínio uint32_t que table_axis_index()/
// table_axis_frac_q8() exigem (table3d.h) — cobre CLT até -100,0°C, folga
// ampla. Só interno a esta função; NVM/UI continuam em °C×10 natural.
constexpr int32_t kEoiClAxisBiasX10 = 1000;

// Mesmo padrão de interp_lambda_delay_3x3() (fuel_trim.cpp) — bilinear 3×3
// à mão sobre os primitivos genéricos de table3d.h (NÃO
// table3d_prepare_lookup/table3d_lookup_*_prepared, que estão fixos a
// kTableAxisSize=20). Substitui o antigo blend 1D só-RPM — ver
// calibration.h para o racional físico (closed-valve depende de calor,
// que falta a frio) e o aviso de que os defaults das células são
// placeholder, não medição.
static uint16_t interp_eoi_3x3(uint32_t rpm_x10, int16_t clt_x10) noexcept
{
    uint32_t clt_axis_biased[kEoiTableSize];
    for (uint8_t i = 0u; i < kEoiTableSize; ++i) {
        clt_axis_biased[i] = static_cast<uint32_t>(
            static_cast<int32_t>(eoi_clt_axis_x10[i]) + kEoiClAxisBiasX10);
    }
    // P3: clamp ao range do eixo ANTES do cast uint32 — clt_x10 < -100 °C (falha de
    // sensor/frio extremo) + bias dava negativo → wrap uint32 → célula "quente" em
    // vez da fria. Agora satura no nó mais frio do eixo.
    int32_t clt_b = static_cast<int32_t>(clt_x10) + kEoiClAxisBiasX10;
    const int32_t ax_lo = static_cast<int32_t>(clt_axis_biased[0]);
    const int32_t ax_hi = static_cast<int32_t>(clt_axis_biased[kEoiTableSize - 1u]);
    if (clt_b < ax_lo) { clt_b = ax_lo; }
    if (clt_b > ax_hi) { clt_b = ax_hi; }
    const uint32_t clt_biased = static_cast<uint32_t>(clt_b);

    const uint8_t xi = table_axis_index(eoi_rpm_axis_x10, kEoiTableSize, rpm_x10);
    const uint8_t yi = table_axis_index(clt_axis_biased, kEoiTableSize, clt_biased);
    const uint8_t fx = table_axis_frac_q8(eoi_rpm_axis_x10, xi, rpm_x10);
    const uint8_t fy = table_axis_frac_q8(clt_axis_biased, yi, clt_biased);

    const int32_t v00 = eoi_table_deg[yi][xi];
    const int32_t v10 = eoi_table_deg[yi][xi + 1u];
    const int32_t v01 = eoi_table_deg[yi + 1u][xi];
    const int32_t v11 = eoi_table_deg[yi + 1u][xi + 1u];

    const int32_t v = bilerp_q8_trunc(v00, v10, v01, v11, fx, fy);

    if (v < 0)   { return 0u; }
    if (v > 719) { return 719u; }
    return static_cast<uint16_t>(v);
}

uint16_t calc_eoi_lead_deg(uint32_t rpm_x10, int16_t clt_x10) noexcept
{
    return interp_eoi_3x3(rpm_x10, clt_x10);
}

}  // namespace ems::engine
