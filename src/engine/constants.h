#pragma once
#include <cstdint>

namespace ems::engine {

// ============================================================================
// Timing Constants
// ============================================================================

/** TIM5 timer tick period in nanoseconds (62.5 MHz = 16 ns/tick) */
inline constexpr uint32_t kTim5TickPeriodNs = 16u;

/** Maximum safe ignition timer delta for 16-bit mode */
inline constexpr uint32_t kTimIgnMaxDelta16 = 0xFFFFu;

// ============================================================================
// Engine Physical Constants (60-2 tooth wheel)
// ============================================================================

/** Total teeth on 60-2 wheel including missing teeth */
inline constexpr uint16_t kTeethPerRev60_2 = 60u;

/** Actual physical teeth (60 - 2 missing) */
inline constexpr uint16_t kRealTeeth60_2 = 58u;

/** Number of cylinders in engine */
inline constexpr uint8_t kCylinderCount = 4u;

/** Crank degrees per engine cycle (4-stroke) */
inline constexpr uint32_t kCrankDegreesPerCycle = 720u;

// Fuel density / stoich / VE / PW limits: engine::cfg in engine_config.h.

// ============================================================================
// Sensor Limits & Defaults
// ============================================================================

/** Coolant temperature minimum in °C × 10 (-40.0°C) */
inline constexpr int16_t kCltMinX10 = -400;

/** Coolant temperature maximum in °C × 10 (150.0°C) */
inline constexpr int16_t kCltMaxX10 = 1500;

/** MAP sensor minimum in bar */
inline constexpr uint16_t kMapMinBarX100 = 10u;

/** MAP sensor maximum in bar */
inline constexpr uint16_t kMapMaxBarX100 = 300u;

/** Default MAP value for limp-home mode in bar */
inline constexpr uint16_t kMapDefaultLimpHome = 50u;

/** Default IAT value for limp-home mode in °C × 10 (25.0°C) */
inline constexpr int16_t kIatDefaultLimpHomeX10 = 250;

/** Default CLT value for limp-home mode in °C × 10 (90.0°C) */
inline constexpr int16_t kCltDefaultLimpHomeX10 = 900;

// ============================================================================
// Flash Memory Timing (from STM32H562 errata ES0565)
// ============================================================================

/** Maximum flash sector erase time in microseconds */
inline constexpr uint32_t kFlashEraseMaxTimeUs = 5000u;

/** Maximum flash word program time in microseconds */
inline constexpr uint32_t kFlashProgramMaxTimeUs = 200u;

/** First flash operation after power-on CPU freeze time in microseconds */
inline constexpr uint32_t kFlashFirstOpFreezeTimeUs = 120u;

/** Minimum interval between calibration saves in milliseconds */
inline constexpr uint32_t kCalibSaveMinIntervalMs = 10000u;

/** Delay before saving runtime seed after engine stop in milliseconds */
inline constexpr uint32_t kRuntimeSeedSaveDelayMs = 2000u;

// ============================================================================
// ADC Recovery Constants
// ============================================================================

/** ADC recovery timeout in loop iterations */
inline constexpr uint32_t kAdcRecoveryTimeout = 1000u;

// ============================================================================
// Ignition System Constants
// ============================================================================

/** Typical ignition coil dwell time in milliseconds */
inline constexpr uint32_t kTypicalDwellTimeMs = 3u;

/** Minimum dwell time in milliseconds */
inline constexpr uint32_t kMinDwellTimeMs = 1u;

/** Maximum dwell time in milliseconds */
inline constexpr uint32_t kMaxDwellTimeMs = 8u;

// ============================================================================
// Fault gating (limp_gating) — 0-threshold knobs stay off for benches
// ============================================================================

// Backstop ABSOLUTO de overboost (SEG-1): independente do alvo e do atuador WG.
// 2.5 bar abs fica acima de qualquer alvo são (tabela default ≤ 1.75 bar) e nunca
// dispara num motor atmosférico/bancada (MAP ≤ ~1.05 bar); bancada com estimulação
// de MAP acima disto desliga o corte com kProtectDisBoost (limp_gating_set_protect_disable).
// A variável boost_cut_map_bar_x100 não tem caminho de NVM nem de UI: o default vale sempre.
inline constexpr uint16_t kBoostCutMapBarX100 = 250u;
inline constexpr uint16_t kBoostCutHystBarX100 = 20u;
// Teto são por célula da tabela de alvo de boost (página 0x09), no boot e no apply.
inline constexpr uint16_t kBoostTargetMaxBarX1000 = 3000u;
// Overtemp crítico corta com o motor a girar, mesmo ao ralenti (SEG-2): o limiar
// de rpm do óleo (kOilProtectRpmX10) não se aplica aqui — junta > stall.
inline constexpr uint32_t kOvertempProtectRpmX10 = 0u;
// SEG-6: faixa sã do avanço de crank (graus). Um escalar mal calibrado não pode
// chegar ao backstop do agendador (+60° BTDC em crank = kickback no arranque).
inline constexpr int16_t kCrankSparkMinDeg = -5;
inline constexpr int16_t kCrankSparkMaxDeg = 15;
inline constexpr uint16_t kOilMinAfterStartBarX1000 = 1500u;
inline constexpr uint32_t kOilAfterStartTimeoutMs = 5000u;
inline constexpr uint32_t kOilRunningTimeoutMs = 500u;
inline constexpr uint32_t kOilProtectRpmX10 = 15000u;
inline constexpr uint32_t kFuelRailProtectRpmX10 = 5000u;
inline constexpr uint32_t kEtbFaultRevLimitRpmX10 = 15000u;
inline constexpr uint8_t kInjDutyResumePct = 20u;
inline constexpr uint16_t kLambdaProtectTimeoutMs = 2000u;
inline constexpr uint16_t kLambdaProtectDevX1000 = 200u;
inline constexpr uint32_t kLambdaProtectMinRpmX10 = 20000u;
inline constexpr uint16_t kLambdaProtectMinLoadBarX100 = 50u;

} // namespace ems::engine
