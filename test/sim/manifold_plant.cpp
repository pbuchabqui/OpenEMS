#include "test/sim/manifold_plant.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Flow function psi(r), r = p_down / p_up. Choked for r <= kCritRatio.
double psi(double r)
{
    if (r <= kCritRatio) {
        return std::sqrt(kGamma) * std::pow(2.0 / (kGamma + 1.0), (kGamma + 1.0) / (2.0 * (kGamma - 1.0)));
    }
    if (r >= 1.0) { return 0.0; }
    const double a = std::pow(r, 2.0 / kGamma);
    const double b = std::pow(r, (kGamma + 1.0) / kGamma);
    return std::sqrt(2.0 * kGamma / (kGamma - 1.0) * (a - b));
}

}  // namespace

double throttle_cda(const ManifoldParams& P, double tps_pct)
{
    const double x = std::min(1.0, std::max(0.0, tps_pct / 100.0));
    return P.cda_leak_m2 + (P.cda_max_m2 - P.cda_leak_m2) * x * x;
}

double throttle_flow(const ManifoldParams& P, double tps_pct, double p_pa)
{
    const double rt = kGasR * P.temp_k;
    return throttle_cda(P, tps_pct) * P.p_amb_pa / std::sqrt(rt) * psi(p_pa / P.p_amb_pa);
}

double engine_ve(const ManifoldParams& P, double rpm, double p_pa)
{
    const double d = (rpm - P.ve_rpm_pk) / P.ve_rpm_pk;
    return P.ve_a + P.ve_p * (p_pa / P.p_amb_pa - 1.0) - P.ve_rpm_k * d * d;
}

double engine_flow(const ManifoldParams& P, double rpm, double p_pa)
{
    const double rt = kGasR * P.temp_k;
    return engine_ve(P, rpm, p_pa) * (rpm / 120.0) * P.displacement_m3 * p_pa / rt;
}

double pulse_shape(const ManifoldParams& P, double ph)
{
    const double f = P.pulse_open_frac;
    ph -= std::floor(ph);
    if (ph >= f) { return 0.0; }
    return (kPi / (2.0 * f)) * std::sin(kPi * ph / f);
}

double steady_state_pa(const ManifoldParams& P, double tps_pct, double rpm)
{
    // f(p) = thr - eng: positive at low p, negative at p_amb (thr -> 0).
    double lo = 100.0, hi = P.p_amb_pa;
    for (int i = 0; i < 200; ++i) {
        const double mid = 0.5 * (lo + hi);
        const double f = throttle_flow(P, tps_pct, mid) - engine_flow(P, rpm, mid);
        if (f > 0.0) { lo = mid; } else { hi = mid; }
    }
    return 0.5 * (lo + hi);
}

double ManifoldTrace::map_at(double ts) const
{
    if (t_s.empty()) { return 0.0; }
    if (ts <= t_s.front()) { return p_kpa.front(); }
    if (ts >= t_s.back()) { return p_kpa.back(); }
    const double fi = (ts - t_s.front()) / dt_out_s;
    size_t i = static_cast<size_t>(fi);
    if (i + 1 >= t_s.size()) { i = t_s.size() - 2; }
    const double f = (ts - t_s[i]) / (t_s[i + 1] - t_s[i]);
    return p_kpa[i] + f * (p_kpa[i + 1] - p_kpa[i]);
}

double ManifoldTrace::event_pressure(double t0, double t1) const
{
    if (t_s.empty() || shape.size() != t_s.size()) { return 0.0; }
    double sw = 0.0, swp = 0.0;
    for (size_t i = 0; i < t_s.size(); ++i) {
        if (t_s[i] < t0 || t_s[i] >= t1) { continue; }
        sw += shape[i];
        swp += shape[i] * p_kpa[i];
    }
    return sw > 0.0 ? swp / sw : map_at(0.5 * (t0 + t1));
}

double ManifoldTrace::mean_at(double ts, double win) const
{
    if (t_s.empty() || cum_kpa.size() != t_s.size()) { return 0.0; }
    const double lo = std::max(t_s.front(), ts - 0.5 * win), hi = std::min(t_s.back(), ts + 0.5 * win);
    if (hi <= lo) { return map_at(ts); }
    auto integral = [&](double x) {
        const double fi = (x - t_s.front()) / dt_out_s;
        size_t i = static_cast<size_t>(fi);
        if (i + 1 >= t_s.size()) { i = t_s.size() - 2; }
        const double dx = x - t_s[i];
        const double slope = (p_kpa[i + 1] - p_kpa[i]) / dt_out_s;
        return cum_kpa[i] + p_kpa[i] * dx + 0.5 * slope * dx * dx;
    };
    return (integral(hi) - integral(lo)) / (hi - lo);
}

ManifoldTrace simulate_manifold(const ManifoldParams& P,
                                const std::function<double(double)>& rpm_at,
                                const std::function<double(double)>& tps_at,
                                double duration_s, double dt_s, int stride)
{
    ManifoldTrace tr;
    const int every = stride < 1 ? 1 : stride;
    tr.dt_out_s = dt_s * every;
    const double rt = kGasR * P.temp_k;
    const double k = rt / P.volume_m3;
    const double ev_per_rev = static_cast<double>(P.n_cyl) / 2.0;   // intake events per crank rev
    double phase = P.phase0;                                        // event phase, cycles
    auto rhs = [&](double t, double p, double ph) {
        const double shape = P.pulsation ? pulse_shape(P, ph) : 1.0;
        return k * (throttle_flow(P, tps_at(t), p) - shape * engine_flow(P, rpm_at(t), p));
    };
    const long n = static_cast<long>(std::llround(duration_s / dt_s));
    double p = P.p0_pa;
    for (long i = 0; i <= n; ++i) {
        const double t = dt_s * static_cast<double>(i);
        const double rate = rpm_at(t) / 60.0 * ev_per_rev;          // events/s (rpm held over the step)
        if (i % every == 0) {
            const double shape = P.pulsation ? pulse_shape(P, phase) : 1.0;
            tr.t_s.push_back(t);
            tr.p_kpa.push_back(p * 1e-3);
            tr.mdot_thr.push_back(throttle_flow(P, tps_at(t), p));
            tr.mdot_eng.push_back(shape * engine_flow(P, rpm_at(t), p));
            tr.shape.push_back(shape);
        }
        const double k1 = rhs(t, p, phase);
        const double k2 = rhs(t + 0.5 * dt_s, p + 0.5 * dt_s * k1, phase + 0.5 * dt_s * rate);
        const double k3 = rhs(t + 0.5 * dt_s, p + 0.5 * dt_s * k2, phase + 0.5 * dt_s * rate);
        const double k4 = rhs(t + dt_s, p + dt_s * k3, phase + dt_s * rate);
        p += dt_s * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
        phase += dt_s * 0.5 * (rate + rpm_at(t + dt_s) / 60.0 * ev_per_rev);
    }
    tr.cum_kpa.assign(tr.t_s.size(), 0.0);
    for (size_t i = 1; i < tr.t_s.size(); ++i) {
        tr.cum_kpa[i] = tr.cum_kpa[i - 1] + 0.5 * (tr.p_kpa[i - 1] + tr.p_kpa[i]) * (tr.t_s[i] - tr.t_s[i - 1]);
    }
    return tr;
}

}  // namespace sim
