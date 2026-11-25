/**
 * Manifold plant self-test (no firmware). The plant is the oracle for later
 * MAP-estimator / fuel scenarios, so it is checked against closed forms and
 * numerical invariants first. Limits come from the maths, not from a baseline.
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>

#include "engine/engine_config.h"
#include "engine/fuel_calc.h"
#include "engine/map_estimator.h"

#include "test/sim/manifold_plant.h"

namespace sim {

namespace {

double flag(bool bad) { return bad ? 1.0 : 0.0; }

// Choked region with constant eta_v is linear: dp/dt = -(p - p_ss)/tau, exact solution.
void choked_exponential(CheckFn check, const char* name, double p0_factor)
{
    ManifoldParams P;
    P.ve_p = 0.0;
    P.ve_rpm_k = 0.0;                    // eta_v = const
    const double rpm = 3000.0, tps = 15.0;
    const double rt = kGasR * P.temp_k;
    const double psi_c = std::sqrt(kGamma) * std::pow(2.0 / (kGamma + 1.0), (kGamma + 1.0) / (2.0 * (kGamma - 1.0)));
    const double mdot = throttle_cda(P, tps) * P.p_amb_pa / std::sqrt(rt) * psi_c;  // choked flow
    const double kk = P.ve_a * (rpm / 120.0) * P.displacement_m3 / rt;               // mdot_eng = kk p
    const double p_ss = mdot / kk;
    const double tau = P.volume_m3 / (rt * kk);
    P.p0_pa = p0_factor * p_ss;
    const bool choked = std::max(P.p0_pa, p_ss) < 0.95 * kCritRatio * P.p_amb_pa;
    check(name, "choked precondition (0=ok)", flag(!choked), 0.0, 0);

    const ManifoldTrace tr = simulate_manifold(
        P, [&](double) { return rpm; }, [&](double) { return tps; }, 1.0, 0.0005);  // ~13 tau: residual < 1e-4 kPa
    double err = 0.0;
    for (size_t i = 0; i < tr.t_s.size(); ++i) {
        const double exact = (p_ss + (P.p0_pa - p_ss) * std::exp(-tr.t_s[i] / tau)) * 1e-3;
        err = std::max(err, std::fabs(tr.p_kpa[i] - exact));
    }
    check(name, "max |p - exact| (kPa)", err, 1e-4, 0);
    check(name, "final |p - p_ss| (kPa)", std::fabs(tr.p_kpa.back() - p_ss * 1e-3), 0.01, 0);
}


// Intake pulsation: half-sine draw per event, normalised to mean 1. With constant inflow (choked
// throttle) and constant eta_v the ripple is (R T / V) * m_event * (max g - min g), with
// g(phi) = phi - (1 - cos(pi phi / f)) / 2 for phi < f and phi - 1 after, f = open fraction.
// Damping by the mean flow (T_event / tau not small) lowers the measured value a little.
void pulsation_selftest(CheckFn check)
{
    ManifoldParams P;
    P.ve_p = 0.0;
    P.ve_rpm_k = 0.0;
    P.pulsation = true;
    const double kPi = 3.14159265358979323846;

    double acc = 0.0;
    const int ns = 20000;
    for (int i = 0; i < ns; ++i) { acc += pulse_shape(P, (i + 0.5) / ns); }
    check("manifold pulsation", "shape mean - 1", std::fabs(acc / ns - 1.0), 1e-4, 0);

    const double rpm = 3000.0, tps = 15.0;
    const double rt = kGasR * P.temp_k;
    const double psi_c = std::sqrt(kGamma) * std::pow(2.0 / (kGamma + 1.0), (kGamma + 1.0) / (2.0 * (kGamma - 1.0)));
    const double mdot = throttle_cda(P, tps) * P.p_amb_pa / std::sqrt(rt) * psi_c;
    const double t_ev = 120.0 / (rpm * P.n_cyl);                 // s per intake event
    const double f = P.pulse_open_frac;
    double gmax = -1e9, gmin = 1e9;
    for (int i = 0; i <= 20000; ++i) {
        const double ph = i / 20000.0;
        const double g = ph < f ? ph - 0.5 * (1.0 - std::cos(kPi * ph / f)) : ph - 1.0;
        gmax = std::max(gmax, g); gmin = std::min(gmin, g);
    }
    const double pp_expected = rt / P.volume_m3 * mdot * t_ev * (gmax - gmin) * 1e-3;   // kPa
    ManifoldParams Q = P;
    Q.pulsation = false;
    const double p_ss = steady_state_pa(Q, tps, rpm);   // choked + const eta_v -> exact mean
    Q.pulsation = true;
    Q.p0_pa = p_ss;
    const ManifoldTrace tr = simulate_manifold(Q, [&](double) { return rpm; }, [&](double) { return tps; }, 1.2, 0.00025);
    double lo = 1e9, hi = -1e9, sum = 0.0;
    long n = 0;
    for (size_t i = 0; i < tr.t_s.size(); ++i) {
        if (tr.t_s[i] < 0.6) { continue; }
        lo = std::min(lo, tr.p_kpa[i]); hi = std::max(hi, tr.p_kpa[i]); sum += tr.p_kpa[i]; ++n;
    }
    std::printf("  pulsation: ripple pp %.3f kPa (formula %.3f), mean %.3f vs %.3f kPa\n",
                hi - lo, pp_expected, sum / n, p_ss * 1e-3);
    check("manifold pulsation", "ripple pp / formula - 1", std::fabs((hi - lo) / pp_expected - 1.0), 0.10, 0);
    {   // draw-weighted mean over one event stays inside the ripple band around the plain mean
        const double t_start = 0.8;      // phase0 = 0: events start at multiples of t_ev
        const double pe = tr.event_pressure(std::ceil(t_start / t_ev) * t_ev, std::ceil(t_start / t_ev) * t_ev + f * t_ev);
        check("manifold pulsation", "event pressure inside ripple band (kPa)", std::fabs(pe - sum / n), hi - lo, 0);
    }
    check("manifold pulsation", "mean p / p_ss - 1", std::fabs(sum / n / (p_ss * 1e-3) - 1.0), 0.01, 0);

    // dt vs dt/2 at 6000 rpm (pulse lasts ~3.5 ms, ~7 RK4 steps of 0.5 ms)
    ManifoldParams H;
    H.pulsation = true;
    H.p0_pa = 40000.0;
    auto rpm_h = [](double) { return 6000.0; };
    auto tps_h = [](double) { return 25.0; };
    const ManifoldTrace a = simulate_manifold(H, rpm_h, tps_h, 0.3, 0.0005, 1);
    const ManifoldTrace b = simulate_manifold(H, rpm_h, tps_h, 0.3, 0.00025, 2);
    double dmax = 0.0;
    for (size_t i = 0; i < a.p_kpa.size() && i < b.p_kpa.size(); ++i) {
        dmax = std::max(dmax, std::fabs(a.p_kpa[i] - b.p_kpa[i]));
    }
    check("manifold pulsation", "6000 rpm dt vs dt/2 max diff (kPa)", dmax, 0.01, 0);
}

}  // namespace

void manifold_selftest(CheckFn check)
{
    std::printf("\n-- Manifold plant self-test --\n");

    choked_exponential(check, "manifold choked up", 0.5);
    choked_exponential(check, "manifold choked down", 1.3);
    pulsation_selftest(check);

    // Unchoked steady state vs an independent root find of thr(p) = eng(p).
    {
        ManifoldParams P;
        const double rpm = 2000.0, tps = 30.0;
        const double p_root = steady_state_pa(P, tps, rpm);
        check("manifold unchoked", "precondition p/p_amb > crit (0=ok)",
              flag(p_root / P.p_amb_pa <= kCritRatio), 0.0, 0);
        const ManifoldTrace tr = simulate_manifold(
            P, [&](double) { return rpm; }, [&](double) { return tps; }, 3.0, 0.0005);
        check("manifold unchoked", "final |p - root| (kPa)", std::fabs(tr.p_kpa.back() - p_root * 1e-3), 0.01, 0);
        const double bal = std::fabs(throttle_flow(P, tps, p_root) - engine_flow(P, rpm, p_root));
        check("manifold unchoked", "flow imbalance at root (kg/s)", bal, 1e-9, 0);
    }

    // Transient crossing the choke point with variable eta_v: tip-in then tip-out, rpm ramp.
    {
        ManifoldParams P;
        P.p0_pa = 40000.0;
        auto rpm = [](double t) { return 1500.0 + 2500.0 * std::min(1.0, t); };
        auto tps = [](double t) {
            if (t < 0.10) { return 15.0; }
            if (t < 0.12) { return 15.0 + (t - 0.10) / 0.02 * 65.0; }   // 20 ms ramp up
            if (t < 0.50) { return 80.0; }
            if (t < 0.52) { return 80.0 - (t - 0.50) / 0.02 * 65.0; }   // 20 ms ramp down
            return 15.0;
        };
        const ManifoldTrace a = simulate_manifold(P, rpm, tps, 1.0, 0.0005, 1);
        const ManifoldTrace b = simulate_manifold(P, rpm, tps, 1.0, 0.00025, 2);  // same sample times
        double dmax = 0.0, pmin = 1e9, pmax = 0.0;
        for (size_t i = 0; i < a.p_kpa.size() && i < b.p_kpa.size(); ++i) {
            dmax = std::max(dmax, std::fabs(a.p_kpa[i] - b.p_kpa[i]));
            pmin = std::min(pmin, a.p_kpa[i]);
            pmax = std::max(pmax, a.p_kpa[i]);
        }
        check("manifold transient", "dt vs dt/2 max diff (kPa)", dmax, 0.001 * P.p_amb_pa * 1e-3, 0);
        check("manifold transient", "p above 0 (0=ok)", flag(pmin <= 0.0), 0.0, 0);
        check("manifold transient", "p - p_amb max (kPa)", pmax - P.p_amb_pa * 1e-3, 1e-6, 0);
        check("manifold transient", "crosses choke (0=ok)",
              flag(!(pmin < kCritRatio * P.p_amb_pa * 1e-3 && pmax > kCritRatio * P.p_amb_pa * 1e-3)), 0.0, 0);

        // Mass balance: integral(mdot_thr - mdot_eng) = V/(R T) (p_end - p_0), trapezoid at dt.
        double dm = 0.0;
        for (size_t i = 1; i < a.t_s.size(); ++i) {
            const double f0 = a.mdot_thr[i - 1] - a.mdot_eng[i - 1];
            const double f1 = a.mdot_thr[i] - a.mdot_eng[i];
            dm += 0.5 * (f0 + f1) * (a.t_s[i] - a.t_s[i - 1]);
        }
        const double m_ref = P.volume_m3 / (kGasR * P.temp_k) * P.p_amb_pa;
        const double dm_exp = P.volume_m3 / (kGasR * P.temp_k) * (a.p_kpa.back() - a.p_kpa.front()) * 1e3;
        check("manifold transient", "mass balance error / m_amb", std::fabs(dm - dm_exp) / m_ref, 1e-3, 0);
    }
}


namespace {

struct EstErr { double rms = 0.0, max = 0.0; };

struct EstRun {
    EstErr est;      // estimator output vs plant truth, kPa
    EstErr raw;      // raw (lagged, noisy, quantised) sensor vs plant truth, kPa
};

struct SensorModel {
    double lag_s = 0.005;     // sensor + RC filter
    double noise_kpa = 0.3;   // gaussian sigma, before quantisation
};

// Drive map_estimator_update on the 2 ms main loop from a plant trace. The
// estimator never sees the truth: only a lagged, noisy sensor quantised to
// bar_x100 (1 kPa), tps, rpm and IAT.
EstRun run_estimator(const ManifoldParams& P, const ManifoldTrace& tr,
                     const std::function<double(double)>& rpm_at,
                     const std::function<double(double)>& tps_at,
                     double duration_s, double t_eval_from_s, bool sensor_valid, const SensorModel& sm,
                     const ems::engine::ManifoldModelParams& mp)
{
    namespace en = ems::engine;
    en::fuel_set_baro_bar_x100(static_cast<uint16_t>(P.p_amb_pa * 1e-3 + 0.5));
    en::map_estimator_init();
    en::map_estimator_set_model_params(mp);
    std::mt19937_64 rng(7);
    std::normal_distribution<double> gauss(0.0, 1.0);
    constexpr double kDt = 0.002;
    const double a = 1.0 - std::exp(-kDt / sm.lag_s);
    double y = tr.map_at(0.0);
    EstRun out;
    double se = 0.0, sr = 0.0;
    long n = 0;
    const long steps = static_cast<long>(std::llround(duration_s / kDt));
    for (long i = 0; i <= steps; ++i) {
        const double t = kDt * static_cast<double>(i);
        const double truth = tr.map_at(t);
        y += a * (truth - y);
        const double meas = y + sm.noise_kpa * gauss(rng);
        const double q = std::min(300.0, std::max(0.0, std::round(meas)));   // bar_x100 == kPa
        const uint16_t est = en::map_estimator_update(
            static_cast<uint16_t>(q), static_cast<uint16_t>(std::lround(tps_at(t) * 10.0)),
            2u, static_cast<uint32_t>(std::lround(rpm_at(t) * 10.0)), 250, sensor_valid);
        if (t >= t_eval_from_s) {
            const double e = static_cast<double>(est) - truth;
            const double r = q - truth;
            se += e * e;
            sr += r * r;
            out.est.max = std::max(out.est.max, std::fabs(e));
            out.raw.max = std::max(out.raw.max, std::fabs(r));
            ++n;
        }
    }
    out.est.rms = std::sqrt(se / static_cast<double>(n));
    out.raw.rms = std::sqrt(sr / static_cast<double>(n));
    return out;
}

}  // namespace

void manifold_estimator_scenarios(CheckFn check)
{
    std::printf("\n-- MAP estimator vs manifold plant --\n");
    ManifoldParams P;
    P.p_amb_pa = 100000.0;                                                   // = firmware baro default
    P.displacement_m3 = static_cast<double>(ems::engine::cfg::kDisplacementCc) * 1e-6;
    const double rpm = 2000.0;
    struct Case { const char* name; double tps0, tps1; };
    const Case cases[] = {{"tip-in 10->60%", 10.0, 60.0}, {"tip-out 60->10%", 60.0, 10.0},
                          {"tip-in 5->100%", 5.0, 100.0}};
    for (const Case& c : cases) {
        ManifoldParams Q = P;
        Q.p0_pa = steady_state_pa(P, c.tps0, rpm);
        auto rpm_at = [&](double) { return rpm; };
        auto tps_at = [&](double t) {
            if (t < 0.5) { return c.tps0; }
            if (t < 0.55) { return c.tps0 + (c.tps1 - c.tps0) * (t - 0.5) / 0.05; }
            return c.tps1;
        };
        const ManifoldTrace tr = simulate_manifold(Q, rpm_at, tps_at, 2.0, 0.0005);
        for (int valid = 1; valid >= 0; --valid) {
          for (int matched = 0; matched <= 1; ++matched) {
            // matched: firmware manifold volume set to the plant's (2.5 L); coefficients stay neutral.
            ems::engine::ManifoldModelParams mp = {5000u, 256u, 256u};
            if (matched != 0) { mp.volume_cc_x10 = static_cast<uint16_t>(Q.volume_m3 * 1e6 * 10.0); }
            const EstRun r = run_estimator(Q, tr, rpm_at, tps_at, 2.0, 0.4, valid != 0, SensorModel{}, mp);
            std::printf("  %-18s %-9s %-11s est rms %6.2f max %6.2f | raw sensor rms %5.2f max %5.2f  (kPa)  p %5.1f -> %5.1f\n",
                        c.name, matched != 0 ? "V matched" : "defaults", valid != 0 ? "sensor ok" : "model only",
                        r.est.rms, r.est.max, r.raw.rms, r.raw.max, tr.p_kpa.front(), tr.p_kpa.back());
            // Requirement: with a healthy sensor the estimator must not be worse than the raw
            // sensor. Passthrough makes the ratio exactly 1.0, so this is a regression guard against
            // blending the uncalibrated model back in (that was 1.5-2.2x worse), not proof of a gain.
            if (valid != 0 && matched == 0) {
                check(c.name, "sensor ok: est/raw rms", r.est.rms / r.raw.rms, 1.0, 0);
                check(c.name, "sensor ok: est/raw max", r.est.max / r.raw.max, 1.0, 0);
            }
          }
        }
    }
}

}  // namespace sim
