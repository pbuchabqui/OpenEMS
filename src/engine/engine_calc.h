#pragma once

#include <cstdint>

#include "drv/ckp.h"
#include "drv/sensors.h"

namespace ems::engine {

/** Corte de rotação do limp-home por sensor (3000 RPM × 10). Fonte única: engine_calc.cpp e o gauge do main. */
inline constexpr uint32_t kLimpRpmLimit_x10 = 30000u;

// One 2 ms engine-control step: MAP estimate (sensor, model on fault), protections (limp gating),
// quick-crank, fuel (VE / trims / AE / X-tau / dP / dead time), advance and
// dwell, then the commit to the scheduler (ecu_sched) and the prime pulse.
// main_stm32.cpp only reads the sensors, calls this and publishes telemetry;
// the host tests and the virtual engine drive the same function.
struct EngineCalcIn {
    uint32_t now_ms;
    ems::drv::CkpSnapshot snap;
    ems::drv::SensorData sensors;
    uint16_t lambda_x1000;          // wideband (CAN), lambda x1000
    bool lambda_valid;              // wideband frame fresh
    int16_t torque_spark_retard_deg;  // TC / launch
};

struct EngineCalcOut {
    bool committed;          // a commit reached the scheduler this step
    int16_t spark_x10;       // last advance committed (0.1 deg BTDC)
    uint32_t dwell_ticks;    // last dwell committed
    uint32_t inj_pw_ticks;   // last per-opening pulse committed
    uint8_t pw_ms_x10;       // telemetry: cycle injector time (0 under cut)
    uint32_t net_pw_us;      // telemetry: net flow time before dP/dead time
    uint16_t map_fused_x100; // MAP used for fuel this step
    bool limp_active;        // sensor limp (MAP/CLT/oil/overtemp)
    bool limp_rpm_cut;       // limp acima de 3000 rpm (com histerese), independente do PROTECT
    uint32_t rpm_max_x10;    // highest rpm seen (diagnostics)
};

const EngineCalcOut& engine_calc_step(const EngineCalcIn& in) noexcept;
void engine_calc_reset() noexcept;
bool engine_calc_limp_active() noexcept;   // P3: limp de sensor p/ STATUS_LIMP_MODE

}  // namespace ems::engine
