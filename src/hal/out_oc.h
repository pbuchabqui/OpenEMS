#pragma once
/**
 * @file hal/out_oc.h
 * INJ/IGN driven by hardware output compare (OEM style: IAW 4SF / MS42 CAPCOM).
 *
 * Each output channel (ECU_CH_* order, same as hal/out_pins.h) either sits on a
 * timer channel (TIM1/TIM8 16-bit for IGN, TIM2 32-bit for INJ) or has no timer
 * and stays on the BSRR path. The scheduler hands an edge to the channel ~100 µs
 * ahead ("active/inactive on match"); the pin then moves on the exact tick,
 * independent of TIM5 ISR latency. Force modes (FORCE_ACTIVE/INACTIVE) override
 * a pending match immediately, so safe-state paths keep working.
 *
 * All timers run from the same 250 MHz kernel clock with PSC=3 as TIM5 (16 ns
 * tick), so TIMx_CNT − TIM5_CNT is a constant measured once at init.
 *
 * Build switches (default 0 = BSRR on the same pins):
 *   EMS_OUT_HW_OC_IGN — coils on TIM1 (VGT6) / TIM8 (RGT6)
 *   EMS_OUT_HW_OC_INJ — injectors on TIM2
 *
 * Hot-path rule: header-inline, included only by engine/ecu_sched.cpp (which is
 * on the hal/regs.h allowlist) and by HAL files — never through out_pins.h.
 */
#include <cstdint>

#include "hal/board_pinout.h"
#include "hal/critical_section.h"
#include "hal/out_pins.h"

#if !defined(EMS_HOST_TEST)
#include "hal/regs.h"
#endif

#ifndef EMS_OUT_HW_OC_IGN
#define EMS_OUT_HW_OC_IGN 0
#endif
#ifndef EMS_OUT_HW_OC_INJ
#define EMS_OUT_HW_OC_INJ 0
#endif

namespace ems::hal {

enum : uint8_t { kOcTimNone = 0U, kOcTim1 = 1U, kOcTim2 = 2U, kOcTim8 = 8U };

struct OutOcMap {
    uint8_t tim;   // kOcTim*
    uint8_t ch;    // timer channel 1..4 (0 = none)
    uint8_t af;    // GPIO alternate function
};

// Indexed by ECU_CH_*: [0]=INJ3 [1]=INJ4 [2]=INJ1 [3]=INJ2 [4]=IGN4 [5]=IGN3 [6]=IGN2 [7]=IGN1.
// AFs: STM32H562VG/RG pin data (ST CubeMX database).
#if EMS_BOARD_IS_VGT6
// VGT6: IGN PE9/11/13/14 = TIM1_CH1–4 (AF1); PE15 in AF1 is TIM1_BKIN (the IGN4 pin
// before) — never a channel. INJ PA5/PB3/PB10/PC4 = TIM2_CH1–4 (AF1, 32-bit).
inline constexpr OutOcMap kOutOcMap[8] = {
    {kOcTim2, 3U, 1U},             // INJ3 PB10 TIM2_CH3
    {kOcTim2, 4U, 1U},             // INJ4 PC4  TIM2_CH4
    {kOcTim2, 1U, 1U},             // INJ1 PA5  TIM2_CH1
    {kOcTim2, 2U, 1U},             // INJ2 PB3  TIM2_CH2
    {kOcTim1, 4U, 1U},             // IGN4 PE14 TIM1_CH4
    {kOcTim1, 3U, 1U},             // IGN3 PE13 TIM1_CH3
    {kOcTim1, 2U, 1U},             // IGN2 PE11 TIM1_CH2
    {kOcTim1, 1U, 1U},             // IGN1 PE9  TIM1_CH1
};
static_assert(kOutBsrrPin[5] == 13U && kOutBsrrPin[6] == 11U && kOutBsrrPin[7] == 9U,
              "VGT6 TIM1 channels need IGN on PE9/PE11/PE13");
static_assert(kOutBsrrPin[4] == 14U, "TIM1_CH4 = PE14 (PE15 in AF1 is TIM1_BKIN)");
static_assert(kOutBsrrPort[2] == kOutPortA && kOutBsrrPin[2] == 5U && kOutBsrrPort[3] == kOutPortB &&
              kOutBsrrPin[3] == 3U && kOutBsrrPort[0] == kOutPortB && kOutBsrrPin[0] == 10U &&
              kOutBsrrPort[1] == kOutPortC && kOutBsrrPin[1] == 4U, "TIM2_CH1-4 = PA5/PB3/PB10/PC4");
#else
// RGT6: IGN PC6–PC9 = TIM8_CH1–4 (AF3); INJ1 PA15 = TIM2_CH1, INJ2 PB3 = TIM2_CH2 (AF1);
// INJ3/INJ4 PC10/PC11 have no timer channel.
inline constexpr OutOcMap kOutOcMap[8] = {
    {kOcTimNone, 0U, 0U},          // INJ3 PC10
    {kOcTimNone, 0U, 0U},          // INJ4 PC11
    {kOcTim2, 1U, 1U},             // INJ1 PA15 TIM2_CH1
    {kOcTim2, 2U, 1U},             // INJ2 PB3  TIM2_CH2
    {kOcTim8, 4U, 3U},             // IGN4 PC9  TIM8_CH4
    {kOcTim8, 3U, 3U},             // IGN3 PC8  TIM8_CH3
    {kOcTim8, 2U, 3U},             // IGN2 PC7  TIM8_CH2
    {kOcTim8, 1U, 3U},             // IGN1 PC6  TIM8_CH1
};
static_assert(kOutBsrrPort[2] == kOutPortA && kOutBsrrPin[2] == 15U, "TIM2_CH1 = PA15");
static_assert(kOutBsrrPort[3] == kOutPortB && kOutBsrrPin[3] == 3U, "TIM2_CH2 = PB3");
static_assert(kOutBsrrPin[7] == 6U && kOutBsrrPin[6] == 7U && kOutBsrrPin[5] == 8U &&
              kOutBsrrPin[4] == 9U, "TIM8_CH1-4 = PC6-PC9");
#endif

inline constexpr bool out_oc_is_ign(uint8_t ch) noexcept { return ch >= 4U && ch < 8U; }

/** Channels the build allows on hardware compare (table × group switch). */
inline constexpr uint8_t out_oc_build_mask() noexcept {
    uint8_t m = 0U;
    for (uint8_t ch = 0U; ch < 8U; ++ch) {
        if (kOutOcMap[ch].tim == kOcTimNone) { continue; }
        const bool on = out_oc_is_ign(ch) ? (EMS_OUT_HW_OC_IGN != 0) : (EMS_OUT_HW_OC_INJ != 0);
        if (on) { m = static_cast<uint8_t>(m | (1U << ch)); }
    }
    return m;
}

inline constexpr bool out_oc_is_32bit(uint8_t ch) noexcept {
    return ch < 8U && kOutOcMap[ch].tim == kOcTim2;
}

/** Bit per ECU_CH_*: 1 once the pin is in AF mode and its timer drives it. */
extern volatile uint8_t g_out_oc_enabled_mask;
/** (TIMx_CNT − TIM5_CNT), measured at init; index 0 = TIM1/TIM8 (16-bit), 1 = TIM2. */
extern volatile uint32_t g_out_oc_offset[2];

inline bool out_oc_on(uint8_t ch) noexcept {
    return ch < 8U && ((g_out_oc_enabled_mask >> ch) & 1U) != 0U;
}

/**
 * Configure the timers, measure the offsets and hand the pins to them.
 * Call after tim5_ic_init() (it touches TIM2) and after ECU_Hardware_Init()
 * (pins already LOW in GPIO mode). Returns the enabled mask.
 */
uint8_t out_oc_hw_init() noexcept;

#if defined(EMS_HOST_TEST)
// Host model of the compare channels. Tests leave model_mask = 0 (pins behave as
// GPIO); a test or the engine simulator sets it before out_oc_hw_init() and calls
// advance() so edges land on the compare tick.
namespace out_oc_host {
extern uint8_t model_mask;
extern uint8_t armed[8];
extern uint8_t arm_high[8];
extern uint32_t arm_ts[8];
extern uint8_t level[8];
extern void (*edge_hook)(uint8_t channel, uint8_t high, uint32_t ts);
/** Fire matches with from < ts ≤ to (TIM5 domain), in time order. */
void advance(uint32_t from, uint32_t to) noexcept;
void reset() noexcept;
}  // namespace out_oc_host

inline void out_oc_arm(uint8_t ch, uint8_t high, uint32_t tim5_ts) noexcept {
    if (!out_oc_on(ch)) { return; }
    out_oc_host::armed[ch] = 1U;
    out_oc_host::arm_high[ch] = high;
    out_oc_host::arm_ts[ch] = tim5_ts;
}

inline void out_oc_force(uint8_t ch, uint8_t high) noexcept {
    if (!out_oc_on(ch)) { return; }
    out_oc_host::armed[ch] = 0U;
    out_oc_host::level[ch] = high;
}

inline uint8_t out_oc_pin_level(uint8_t ch) noexcept {
    return (ch < 8U) ? out_oc_host::level[ch] : 0U;
}
#else

inline uint32_t out_oc_tim_base(uint8_t tim) noexcept {
    switch (tim) {
    case kOcTim1: return TIM1_BASE;
    case kOcTim2: return TIM2_BASE;
    default:      return TIM8_BASE;
    }
}

inline volatile uint32_t& out_oc_reg(uint32_t addr) noexcept {
    return *reinterpret_cast<volatile uint32_t*>(addr);
}

// OCxM is 4 bits on the H5: [2:0] at bit 4/12 of CCMRx, [3] at bit 16/24.
// 1 = active on match, 2 = inactive on match, 4 = force inactive, 5 = force active.
inline void out_oc_set_mode(uint8_t ch, uint32_t mode) noexcept {
    const OutOcMap m = kOutOcMap[ch];
    const uint32_t base = out_oc_tim_base(m.tim);
    const bool odd = (m.ch & 1U) != 0U;           // CH1/CH3 low half, CH2/CH4 high half
    const uint32_t lo_shift = odd ? 4U : 12U;
    const uint32_t hi_bit = odd ? 16U : 24U;
    const uint32_t clr = (7U << lo_shift) | (1U << hi_bit);
    volatile uint32_t& ccmr = out_oc_reg(base + ((m.ch <= 2U) ? TIM_CCMR1_OFF : TIM_CCMR2_OFF));
    CriticalSectionGuard guard;  // CCMR is shared by two channels: RMW must be atomic
    ccmr = (ccmr & ~clr) | (mode << lo_shift);
}

inline void out_oc_arm(uint8_t ch, uint8_t high, uint32_t tim5_ts) noexcept {
    if (!out_oc_on(ch)) { return; }
    const OutOcMap m = kOutOcMap[ch];
    const bool w32 = (m.tim == kOcTim2);
    uint32_t ccr = tim5_ts + g_out_oc_offset[w32 ? 1U : 0U];
    if (!w32) { ccr &= 0xFFFFU; }
    out_oc_reg(out_oc_tim_base(m.tim) + TIM_CCR1_OFF + 4U * (m.ch - 1U)) = ccr;
    out_oc_set_mode(ch, (high != 0U) ? 1U : 2U);
}

inline void out_oc_force(uint8_t ch, uint8_t high) noexcept {
    if (!out_oc_on(ch)) { return; }
    out_oc_set_mode(ch, (high != 0U) ? 5U : 4U);
}

inline uint8_t out_oc_pin_level(uint8_t ch) noexcept {
    if (ch >= 8U) { return 0U; }
    uint32_t base;
    switch (kOutBsrrPort[ch]) {
    case kOutPortA: base = GPIOA_BASE; break;
    case kOutPortB: base = GPIOB_BASE; break;
    case kOutPortE: base = GPIOE_BASE; break;
    default:        base = GPIOC_BASE; break;
    }
    return static_cast<uint8_t>((out_oc_reg(base + GPIO_IDR_OFF) >> kOutBsrrPin[ch]) & 1U);
}
#endif

}  // namespace ems::hal
