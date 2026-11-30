/**
 * @file hal/out_oc.cpp
 * Init of the INJ/IGN output-compare timers (see hal/out_oc.h) + host model.
 */
#include "hal/out_oc.h"

namespace ems::hal {

volatile uint8_t g_out_oc_enabled_mask = 0U;
volatile uint32_t g_out_oc_offset[2] = {0U, 0U};

#if defined(EMS_HOST_TEST)

namespace out_oc_host {
uint8_t model_mask = 0U;
uint8_t armed[8] = {};
uint8_t arm_high[8] = {};
uint32_t arm_ts[8] = {};
uint8_t level[8] = {};
void (*edge_hook)(uint8_t, uint8_t, uint32_t) = nullptr;

void advance(uint32_t from, uint32_t to) noexcept {
    for (;;) {
        int8_t best = -1;
        for (uint8_t c = 0U; c < 8U; ++c) {
            if (armed[c] == 0U) { continue; }
            const int32_t d_from = static_cast<int32_t>(arm_ts[c] - from);
            const int32_t d_to = static_cast<int32_t>(arm_ts[c] - to);
            if (d_from <= 0 || d_to > 0) { continue; }
            if (best < 0 || static_cast<int32_t>(arm_ts[c] - arm_ts[best]) < 0) {
                best = static_cast<int8_t>(c);
            }
        }
        if (best < 0) { return; }
        const uint8_t c = static_cast<uint8_t>(best);
        armed[c] = 0U;
        level[c] = arm_high[c];
        if (edge_hook != nullptr) { edge_hook(c, arm_high[c], arm_ts[c]); }
    }
}

void reset() noexcept {
    model_mask = 0U;
    for (uint8_t c = 0U; c < 8U; ++c) { armed[c] = 0U; arm_high[c] = 0U; arm_ts[c] = 0U; level[c] = 0U; }
    edge_hook = nullptr;
    g_out_oc_enabled_mask = 0U;
    g_out_oc_offset[0] = 0U;
    g_out_oc_offset[1] = 0U;
}
}  // namespace out_oc_host

uint8_t out_oc_hw_init() noexcept {
    // Host: the model is opt-in at runtime (the build switches are for firmware images).
    uint8_t table = 0U;
    for (uint8_t ch = 0U; ch < 8U; ++ch) {
        if (kOutOcMap[ch].tim != kOcTimNone) { table = static_cast<uint8_t>(table | (1U << ch)); }
    }
    g_out_oc_enabled_mask = static_cast<uint8_t>(table & out_oc_host::model_mask);
    return g_out_oc_enabled_mask;
}

#else

namespace {

void timer_start(uint8_t tim, uint32_t arr) noexcept {
    const uint32_t b = out_oc_tim_base(tim);
    out_oc_reg(b + TIM_CR1_OFF) = 0U;
    out_oc_reg(b + TIM_PSC_OFF) = 3U;     // 250 MHz / 4 = 62.5 MHz, same tick as TIM5
    out_oc_reg(b + TIM_ARR_OFF) = arr;
    // Every channel forced inactive (output LOW), outputs enabled, active high.
    out_oc_reg(b + TIM_CCMR1_OFF) = TIM_CCMR1_OC1M_FORCE_INACTIVE | TIM_CCMR1_OC2M_FORCE_INACTIVE;
    out_oc_reg(b + TIM_CCMR2_OFF) = TIM_CCMR2_OC3M_FORCE_INACTIVE | TIM_CCMR2_OC4M_FORCE_INACTIVE;
    out_oc_reg(b + TIM_DIER_OFF) = 0U;
    out_oc_reg(b + TIM_CCER_OFF) = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    if (tim != kOcTim2) {
        out_oc_reg(b + TIM_RCR_OFF) = 0U;
        out_oc_reg(b + TIM_BDTR_OFF) = TIM_BDTR_MOE;   // advanced timer: outputs gated by MOE
    }
    out_oc_reg(b + TIM_EGR_OFF) = TIM_EGR_UG;
    out_oc_reg(b + TIM_CR1_OFF) = TIM_CR1_CEN;
}

// TIMx − TIM5: bracket a TIMx read between two TIM5 reads and keep the tightest
// sample. Same clock and prescaler, so the result is a constant (±1 tick).
uint32_t measure_offset(uint8_t tim) noexcept {
    const uint32_t cnt = out_oc_tim_base(tim) + TIM_CNT_OFF;
    CriticalSectionGuard guard;
    uint32_t best_span = 0xFFFFFFFFU;
    uint32_t best_off = 0U;
    for (uint8_t k = 0U; k < 8U; ++k) {
        const uint32_t a = TIM5_CNT;
        const uint32_t x = out_oc_reg(cnt);
        const uint32_t c = TIM5_CNT;
        const uint32_t span = c - a;
        if (span < best_span) {
            best_span = span;
            best_off = x - (a + span / 2U);
        }
    }
    return best_off;
}

void pin_to_af(uint8_t ch) noexcept {
    const uint8_t pin = kOutBsrrPin[ch];
    const uint8_t af = kOutOcMap[ch].af;
    switch (kOutBsrrPort[ch]) {
    case kOutPortA: gpio_set_af(&GPIOA_MODER, &GPIOA_AFRL, &GPIOA_AFRH, &GPIOA_OSPEEDR, pin, af); break;
    case kOutPortB: gpio_set_af(&GPIOB_MODER, &GPIOB_AFRL, &GPIOB_AFRH, &GPIOB_OSPEEDR, pin, af); break;
    case kOutPortE: gpio_set_af(&GPIOE_MODER, &GPIOE_AFRL, &GPIOE_AFRH, &GPIOE_OSPEEDR, pin, af); break;
    default:        gpio_set_af(&GPIOC_MODER, &GPIOC_AFRL, &GPIOC_AFRH, &GPIOC_OSPEEDR, pin, af); break;
    }
}

}  // namespace

uint8_t out_oc_hw_init() noexcept {
    constexpr uint8_t want = out_oc_build_mask();
    g_out_oc_enabled_mask = 0U;
    if (want == 0U) { return 0U; }

    // The offset is constant only if APB1 (TIM2/TIM5) and APB2 (TIM1/TIM8) timer
    // clocks are equal: CFGR2.PPRE1[6:4] == PPRE2[10:8]. Otherwise stay on BSRR.
    const uint32_t cfgr2 = RCC_CFGR2;
    if (((cfgr2 >> 4) & 7U) != ((cfgr2 >> 8) & 7U)) { return 0U; }

    bool use1 = false, use2 = false, use8 = false;
    for (uint8_t ch = 0U; ch < 8U; ++ch) {
        if (((want >> ch) & 1U) == 0U) { continue; }
        use1 = use1 || kOutOcMap[ch].tim == kOcTim1;
        use2 = use2 || kOutOcMap[ch].tim == kOcTim2;
        use8 = use8 || kOutOcMap[ch].tim == kOcTim8;
    }
    if (use1) { RCC_APB2ENR |= RCC_APB2ENR_TIM1EN; }
    if (use8) { RCC_APB2ENR |= RCC_APB2ENR_TIM8EN; }
    if (use2) { RCC_APB1LENR |= RCC_APB1LENR_TIM2EN; }
    (void)RCC_APB2ENR;
    (void)RCC_APB1LENR;

    // TIM2 is shared with nothing else when INJ OC is on (EWG guarded in ewg_driver.cpp);
    // tim5_ic_init() only cleared its CCER/DIER, so it must run before this.
    if (use1) { timer_start(kOcTim1, 0xFFFFU); g_out_oc_offset[0] = measure_offset(kOcTim1); }
    if (use8) { timer_start(kOcTim8, 0xFFFFU); g_out_oc_offset[0] = measure_offset(kOcTim8); }
    if (use2) { timer_start(kOcTim2, 0xFFFFFFFFU); g_out_oc_offset[1] = measure_offset(kOcTim2); }

    // Hand the pins over: ODR is LOW (out_pins_hw_init) and OCxREF is forced LOW,
    // so the GPIO→AF switch is glitch-free.
    for (uint8_t ch = 0U; ch < 8U; ++ch) {
        if (((want >> ch) & 1U) != 0U) { pin_to_af(ch); }
    }
    g_out_oc_enabled_mask = want;
    return want;
}

#endif

}  // namespace ems::hal
