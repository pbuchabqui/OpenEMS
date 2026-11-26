#include "engine/limp_gating.h"

#include "engine/calibration.h"
#include "engine/constants.h"
#include "engine/cut_reason.h"
#include "engine/ecu_sched.h"
#include "engine/spark_skip.h"

#include <cstdint>

bool            g_rev_limit_active = false;
extern uint32_t g_dbg_rev_limit_trips;
extern uint32_t g_dbg_rev_limit_rpm_x10;

namespace ems::engine {

uint16_t boost_cut_map_bar_x100          = kBoostCutMapBarX100;
uint16_t oil_min_after_start_bar_x1000   = kOilMinAfterStartBarX1000;
uint16_t lambda_protect_timeout_ms       = kLambdaProtectTimeoutMs;
uint16_t lambda_protect_dev_x1000        = kLambdaProtectDevX1000;
uint32_t lambda_protect_min_rpm_x10      = kLambdaProtectMinRpmX10;
uint16_t lambda_protect_min_load_bar_x100 = kLambdaProtectMinLoadBarX100;

namespace {

struct Hysteresis {
    bool state = false;
    bool test(bool rising, bool falling) noexcept {
        if (rising) {
            state = true;
        } else if (falling) {
            state = false;
        }
        return state;
    }
};

Hysteresis g_rev_hyst;
Hysteresis g_boost_hyst;
Hysteresis g_inj_duty_hyst;

bool     g_etb_problem           = false;
uint32_t g_fault_rev_x10         = 0xFFFFFFFFu;
bool     g_had_oil_after_start   = false;
bool     g_seen_running          = false;
uint32_t g_run_start_ms          = 0u;
bool     g_lambda_cut            = false;
bool     g_lambda_blind_cut      = false;
bool     g_lambda_ever_valid     = false;
bool     g_lambda_seen           = false;
uint32_t g_lambda_good_ms        = 0u;
uint32_t g_oil_low_ms            = 0u;
bool     g_oil_low_seen          = false;

bool g_allow_inj      = true;
bool g_allow_ign      = true;
bool g_fuel_protect   = false;
bool g_half_lockout   = false;
bool g_rev_active     = false;
uint16_t g_protect_disable = 0u;

void set_fault_rev_limit_x10(uint32_t limit_x10) noexcept {
    if (limit_x10 < g_fault_rev_x10) {
        g_fault_rev_x10 = limit_x10;
    }
}

void commit_masks(uint8_t inj, uint8_t ign) noexcept {
    ::ecu_sched_set_inj_inhibit_mask(inj);
    ::ecu_sched_set_ign_inhibit_mask(ign);
}

}  // namespace

#if defined(EMS_HOST_TEST)
void limp_gating_test_reset() noexcept {
    g_rev_hyst = Hysteresis{};
    g_boost_hyst = Hysteresis{};
    g_inj_duty_hyst = Hysteresis{};
    g_etb_problem = false;
    g_fault_rev_x10 = 0xFFFFFFFFu;
    g_had_oil_after_start = false;
    g_seen_running = false;
    g_run_start_ms = 0u;
    g_lambda_cut = false;
    g_lambda_blind_cut = false;
    g_lambda_ever_valid = false;
    g_lambda_seen = false;
    g_lambda_good_ms = 0u;
    g_oil_low_ms = 0u;
    g_oil_low_seen = false;
    g_allow_inj = true;
    g_allow_ign = true;
    g_fuel_protect = false;
    g_half_lockout = false;
    g_rev_active = false;
    g_protect_disable = 0u;
    g_rev_limit_active = false;
    g_fuel_cut_reasons = 0u;
    g_spark_cut_reasons = 0u;
}
#endif

void limp_gating_set_protect_disable(uint16_t mask) noexcept {
    g_protect_disable = static_cast<uint16_t>(mask & kProtectDisWritable);
    if ((g_protect_disable & kProtectDisOil) != 0u) {
        g_oil_low_seen = false;
        g_had_oil_after_start = true;  // don't trip the 5 s window on release
    }
    if ((g_protect_disable & kProtectDisLambda) != 0u) {
        g_lambda_cut = false;
        g_lambda_blind_cut = false;
        g_lambda_ever_valid = false;
        g_lambda_seen = false;
    }
}

void limp_gating_or_fuel_reason(uint16_t bit) noexcept {
    g_fuel_cut_reasons = static_cast<uint16_t>(g_fuel_cut_reasons | bit);
}

bool limp_gating_limp_rpm_disabled() noexcept {
    return (g_protect_disable & kProtectDisLimpRpm) != 0u;
}

void limp_gating_clear_etb_problem() noexcept {
    g_etb_problem = false;
    g_fault_rev_x10 = 0xFFFFFFFFu;   // só o problema de ETB baixa este limite
}

void limp_gating_report_etb_problem() noexcept {
    g_etb_problem = true;
    set_fault_rev_limit_x10(kEtbFaultRevLimitRpmX10);
}

LimpGatingResult limp_gating_update(const LimpGatingInputs& in) noexcept {
    const uint16_t dis = g_protect_disable;
    const bool oil_off  = (dis & kProtectDisOil) != 0u;
    const bool rail_off = (dis & kProtectDisRail) != 0u;
    const bool ot_off   = (dis & kProtectDisOvertemp) != 0u;
    const bool diag_off = (dis & kProtectDisDiag) != 0u;
    const bool lam_off  = (dis & kProtectDisLambda) != 0u;
    const bool etb_off  = (dis & kProtectDisEtbLimp) != 0u;
    const bool limp_off = (dis & kProtectDisLimpRpm) != 0u;
    const bool boost_off = (dis & kProtectDisBoost) != 0u;
    const bool duty_off  = (dis & kProtectDisInjDuty) != 0u;

    if (in.etb_fault && !etb_off) {
        limp_gating_report_etb_problem();
    }

    const uint32_t hard = rev_limit_rpm_x10;
    const uint32_t hyst = rev_limit_soft_window_x10;
    const uint32_t resume = (hard > hyst) ? hard - hyst : 0u;
    const bool rev_cut = g_rev_hyst.test(in.rpm_x10 >= hard, in.rpm_x10 <= resume);
    if (rev_cut && !g_rev_active) {
        ++g_dbg_rev_limit_trips;
        g_dbg_rev_limit_rpm_x10 = in.rpm_x10;
    }
    g_rev_active = rev_cut;
    g_rev_limit_active = rev_cut;

    // Dead/unplugged oil sensor: do not idle. Cranking still allowed
    // (pressure is not up yet); the cut hits as soon as cranking ends.
    // Bench without an oil sensor uses PROTECT bit 0, not this path.
    const bool oil_range_cut =
        !oil_off && in.oil_fault && !in.cranking && (in.rpm_x10 > 0u);
    const bool fuel_rail_cut =
        !rail_off && in.fuel_press_fault && (in.rpm_x10 > kFuelRailProtectRpmX10);
    // SEG-2: overtemp crítico corta em qualquer rpm com motor a marchar (inclusive
    // ralenti). Cranking excluído para permitir partida a quente. O limiar de rpm
    // do óleo NÃO se reutiliza aqui (era o ponto cego: ventoinha avariada em idle).
    const bool overtemp_cut =
        !ot_off && in.overtemp_crit && !in.cranking &&
        (in.rpm_x10 > kOvertempProtectRpmX10);

    const bool running = !in.cranking && (in.rpm_x10 > 0u);
    bool oil_after_start_cut = false;
    if (!running) {
        g_had_oil_after_start = false;
        g_seen_running = false;
        g_oil_low_seen = false;
    } else {
        if (!g_seen_running) {
            g_run_start_ms = in.now_ms;
            g_seen_running = true;
        }
        const uint16_t min_oil = oil_min_after_start_bar_x1000;
        const uint32_t elapsed = in.now_ms - g_run_start_ms;
        if (oil_off) {
            // Oil protect disabled: do not accumulate oil-cut timers.
        } else if (min_oil > 0u && !in.oil_fault) {
            if (elapsed <= kOilAfterStartTimeoutMs) {
                if (in.oil_press_bar_x1000 >= min_oil) {
                    g_had_oil_after_start = true;
                }
            }
            if (elapsed > kOilAfterStartTimeoutMs && !g_had_oil_after_start) {
                oil_after_start_cut = true;
            }
        }
        // Running protect: live sensor below min for kOilRunningTimeoutMs.
        if (!oil_off && min_oil > 0u && !in.oil_fault &&
            (in.rpm_x10 > kOilProtectRpmX10)) {
            if (in.oil_press_bar_x1000 >= min_oil) {
                g_oil_low_seen = false;
            } else {
                if (!g_oil_low_seen) {
                    g_oil_low_ms = in.now_ms;
                    g_oil_low_seen = true;
                }
                if ((in.now_ms - g_oil_low_ms) >= kOilRunningTimeoutMs) {
                    oil_after_start_cut = true;
                }
            }
        }
    }

    const uint16_t map_cut = boost_cut_map_bar_x100;
    bool boost_cut = false;
    if (map_cut != 0u) {
        const uint16_t fall = (map_cut > kBoostCutHystBarX100)
            ? static_cast<uint16_t>(map_cut - kBoostCutHystBarX100)
            : 0u;
        boost_cut = g_boost_hyst.test(in.map_bar_x100 > map_cut,
                                      in.map_bar_x100 < fall);
    } else {
        g_boost_hyst.state = false;
    }

    const bool inj_duty_hold = g_inj_duty_hyst.test(
        in.inj_duty_cut, in.inj_duty_pct < kInjDutyResumePct);

    const bool no_sync_running =
        !in.full_sync && !in.half_sync && !in.cranking && (in.rpm_x10 > 0u);

    const uint16_t lam_timeout = lambda_protect_timeout_ms;
    if (lam_off || lam_timeout == 0u) {
        g_lambda_cut = false;
        g_lambda_blind_cut = false;
        g_lambda_ever_valid = false;
        g_lambda_seen = false;
    } else {
        const bool in_band =
            (in.rpm_x10 >= lambda_protect_min_rpm_x10) &&
            (in.map_bar_x100 >= lambda_protect_min_load_bar_x100);
        const uint16_t max_lam = static_cast<uint16_t>(
            in.lambda_target_x1000 + lambda_protect_dev_x1000);
        const bool lean = in.lambda_valid && (in.lambda_x1000 > max_lam);
        // SEG-10: WBO2 que CAI dentro da banda é condição de falha (antes falhava-aberto:
        // o timer nunca expirava sem lambda_valid). Mas só se já houve leitura válida —
        // motor sem WBO2 instalado (open-loop, ever_valid=false) não corta por isto.
        if (in.lambda_valid) { g_lambda_ever_valid = true; }
        const bool blind = in_band && !in.lambda_valid && g_lambda_ever_valid;
        const bool currently_good = !in_band || (!lean && !blind);
        if (!g_lambda_seen || currently_good) {
            g_lambda_good_ms = in.now_ms;
            g_lambda_seen = true;
        }
        if (!g_lambda_cut &&
            (in.now_ms - g_lambda_good_ms) >= static_cast<uint32_t>(lam_timeout)) {
            g_lambda_cut = true;
            g_lambda_blind_cut = blind;
        }
        // FOME restore: lean-out cut lifts only after leaving the load/rpm/TPS
        // band (driver lift), not the first good AFR sample at WOT.
        const bool restore_band =
            (in.rpm_x10 < lambda_protect_min_rpm_x10) ||
            (in.map_bar_x100 < lambda_protect_min_load_bar_x100) ||
            (in.tps_pct_x10 < 200u);
        const bool lean_ok = in.lambda_valid && (in.lambda_x1000 <= max_lam);
        // Corte por WBO2 cego: restaura ao sair da banda (perigo gone) OU quando o
        // feedback volta são — não pode ficar preso à espera de um O2 que não volta.
        const bool restore = g_lambda_blind_cut
            ? (restore_band || lean_ok)
            : (restore_band && lean_ok);
        if (g_lambda_cut && restore) {
            g_lambda_cut = false;
            g_lambda_blind_cut = false;
            g_lambda_good_ms = in.now_ms;
        }
    }

    const bool etb_rev_cut =
        !etb_off && g_etb_problem && (in.rpm_x10 > g_fault_rev_x10);

    const bool fuel_protect =
        (!limp_off && in.limp_rpm_cut) ||
        oil_range_cut || oil_after_start_cut || fuel_rail_cut || overtemp_cut ||
        (!diag_off && in.diag_critical) || in.fatal_cut;
    // Encoder (half_sync_allows_fuel): TIM2 360° — lock only on flood/protect
    // or no-sync. Hall: HALF after crank is unknown 720° — lock running fuel.
    const bool half_lockout =
        (in.half_sync && (in.flood_clear || fuel_protect)) ||
        (in.half_sync && !in.half_sync_allows_fuel && !in.cranking) ||
        no_sync_running;

    const bool inj_cut =
        fuel_protect || rev_cut || half_lockout || in.flood_clear ||
        etb_rev_cut ||
        (!duty_off && inj_duty_hold) ||
        (!boost_off && boost_cut) ||
        (!lam_off && g_lambda_cut);
    const bool ign_cut =
        (!limp_off && in.limp_rpm_cut) || oil_range_cut || overtemp_cut ||
        (!diag_off && in.diag_critical) || in.fatal_cut;

    uint16_t fr = 0u;
    uint16_t sr = 0u;
    if (rev_cut)            { fr |= kFuelCutRevLimit; }
    if (!limp_off && in.limp_rpm_cut)  { fr |= kFuelCutLimpRpm;   sr |= kSparkCutLimpRpm; }
    if (oil_range_cut || oil_after_start_cut) {
        fr |= kFuelCutOilPress;
        if (oil_range_cut) { sr |= kSparkCutOilPress; }
    }
    if (fuel_rail_cut)      { fr |= kFuelCutFuelRail; }
    if (overtemp_cut)       { fr |= kFuelCutOvertemp;  sr |= kSparkCutOvertemp; }
    if ((!diag_off && in.diag_critical) || in.fatal_cut) {
        fr |= kFuelCutDiagCrit;  sr |= kSparkCutDiagCrit;
    }
    if (half_lockout) { fr |= kFuelCutNoSync; }
    if (in.flood_clear)     { fr |= kFuelCutFlood; }
    if (!duty_off && inj_duty_hold)    { fr |= kFuelCutInjDuty; }
    if (!boost_off && boost_cut)       { fr |= kFuelCutBoost; }
    if (!lam_off && g_lambda_cut)      { fr |= kFuelCutLambda; }
    if (etb_rev_cut)        { fr |= kFuelCutEtbFault; }

    const uint8_t skip = spark_skip_mask();
    if (skip != 0u) {
        sr |= kSparkSkipActive;
    }

    const uint8_t inj_mask = inj_cut ? 0x0Fu : 0u;
    const uint8_t ign_mask = static_cast<uint8_t>(
        (ign_cut ? 0x0Fu : 0u) | skip);

    g_allow_inj = !inj_cut;
    g_allow_ign = !ign_cut;
    g_fuel_protect = fuel_protect;
    g_half_lockout = half_lockout;

    g_fuel_cut_reasons  = fr;
    g_spark_cut_reasons = sr;
    commit_masks(inj_mask, ign_mask);

    LimpGatingResult out{};
    out.inj_inhibit_mask  = inj_mask;
    out.ign_inhibit_mask  = ign_mask;
    out.allow_injection   = g_allow_inj;
    out.allow_ignition    = g_allow_ign;
    out.rev_limit_active  = rev_cut;
    out.fuel_protect_cut  = fuel_protect;
    out.half_fuel_lockout = half_lockout;
    return out;
}

}  // namespace ems::engine
