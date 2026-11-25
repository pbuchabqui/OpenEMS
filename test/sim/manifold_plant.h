#pragma once
/**
 * Intake-manifold plant for the virtual engine (host only, double precision).
 *
 * One lumped isothermal volume filled by the throttle and emptied by the
 * engine:   dp/dt = (R T / V) (mdot_thr - mdot_eng)
 *
 *   mdot_thr = CdA(tps) p_amb / sqrt(R T) psi(p / p_amb)     (Saint-Venant, choked
 *                                                             below the critical ratio)
 *   mdot_eng = eta_v(p, rpm) (rpm / 120) Vd p / (R T)        (speed-density)
 *
 * It is the oracle for the firmware's MAP estimator and fuel chain, so its
 * parameters are the *truth* and are deliberately independent of the firmware's
 * fixed-point model (map_estimator.cpp). It has no firmware dependency and does
 * not feed back into the engine kinematics: rpm and tps are imposed by the test.
 *
 * Not a timing model: it says nothing about TIM5 jitter or latency.
 */
#include <functional>
#include <vector>

namespace sim {

struct ManifoldParams {
    double volume_m3 = 2.5e-3;        // plenum + runners
    double displacement_m3 = 1.6e-3;  // swept volume, all cylinders
    double temp_k = 298.15;
    double p_amb_pa = 101325.0;
    double cda_max_m2 = 1.57e-3;      // Cd * A at 100 % throttle
    double cda_leak_m2 = 2.0e-5;      // Cd * A at 0 % (idle bypass + leakage)
    // eta_v = ve_a + ve_p (p/p_amb - 1) - ve_rpm_k ((rpm - ve_rpm_pk) / ve_rpm_pk)^2
    double ve_a = 0.85;
    double ve_p = 0.10;
    double ve_rpm_k = 0.15;
    double ve_rpm_pk = 4500.0;
    double p0_pa = 101325.0;          // initial manifold pressure
    // Intake pulsation: the engine draws air in one half-sine pulse per intake event
    // (n_cyl events per 720 deg), valve open for pulse_open_frac of the event period.
    // The pulse is normalised to mean 1, so mean flow (and mean pressure) is unchanged.
    bool pulsation = false;
    int n_cyl = 4;
    double pulse_open_frac = 0.7;
    double phase0 = 0.0;              // intake-event phase at t = 0, in cycles (events start at integer phase)
};

constexpr double kGasR = 287.05;      // J/(kg K), dry air
constexpr double kGamma = 1.4;
constexpr double kCritRatio = 0.5282817877;   // (2/(gamma+1))^(gamma/(gamma-1))

/** Cd*A of the throttle at tps_pct (0..100), m^2. Area follows (tps)^2 plus the leak. */
double throttle_cda(const ManifoldParams& P, double tps_pct);

/** Throttle mass flow into the manifold at manifold pressure p_pa, kg/s (>= 0). */
double throttle_flow(const ManifoldParams& P, double tps_pct, double p_pa);

/** Volumetric efficiency used by the engine flow. */
double engine_ve(const ManifoldParams& P, double rpm, double p_pa);

/** Engine mass flow out of the manifold, kg/s. */
double engine_flow(const ManifoldParams& P, double rpm, double p_pa);

/** Normalised intake draw shape at event phase in [0,1): half-sine over pulse_open_frac, mean 1. */
double pulse_shape(const ManifoldParams& P, double event_phase);

/** Pressure where throttle and engine flows balance (bisection), Pa. */
double steady_state_pa(const ManifoldParams& P, double tps_pct, double rpm);

struct ManifoldTrace {
    double dt_out_s = 0.0;                     // sample spacing of the vectors below
    std::vector<double> t_s;
    std::vector<double> p_kpa;                 // manifold absolute pressure
    std::vector<double> mdot_thr, mdot_eng;    // kg/s at the sample instants
    double map_at(double t_s) const;           // kPa, linear interpolation, clamped
    std::vector<double> shape;                 // draw shape at the sample instants (1 without pulsation)
    std::vector<double> cum_kpa;               // running integral of p_kpa (trapezoid), for mean_at
    /** Draw-weighted mean pressure over [t0,t1] (sum shape*p / sum shape), kPa: the pressure one cylinder's event breathes. */
    double event_pressure(double t0_s, double t1_s) const;
    /** Centred moving average of p over win_s (clamped at the ends), kPa: cycle-mean "truth" under ripple. */
    double mean_at(double t_s, double win_s) const;
};

/**
 * Integrate with RK4, fixed step dt_s from t = 0 to duration_s. Every
 * `stride`-th step is stored (stride 1 = every step).
 */
ManifoldTrace simulate_manifold(const ManifoldParams& P,
                                const std::function<double(double)>& rpm_at,
                                const std::function<double(double)>& tps_at,
                                double duration_s, double dt_s, int stride = 1);

/** Plant self-test (no firmware). check(scenario, what, value, limit, xfail_stage): value <= limit passes. */
using CheckFn = void (*)(const char*, const char*, double, double, int);
void manifold_selftest(CheckFn check);

/** MAP estimator against the plant (needs the firmware objects linked in). */
void manifold_estimator_scenarios(CheckFn check);

}  // namespace sim
