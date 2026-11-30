/**
 * @file test/test_out_pins_vgt6.cpp
 * VGT6 INJ/IGN BSRR coverage — standalone host binary (make host-test-vgt6).
 *
 * The main host regression is compiled -DEMS_BOARD_RGT6, so out_pins.h's
 * compile-time VGT6 tables (INJ PA5/PB3/PB10/PC4, IGN PE9/11/13/14) never run there.
 * This binary is built -DEMS_BOARD_VGT6 to exercise the real VGT6 branch of
 * out_pin_write / out_pins_hw_init, mirroring test_out_pins_bsrr_rgt6.
 */
#include "test/harness.h"

#include <cstdint>
#include <cstdio>

#include "engine/ecu_sched.h"  // ECU_CH_* (header-only #defines)
#include "hal/out_pins.h"
#include "hal/out_oc.h"

namespace {

// Snapshot port index (A=0 B=1 C=2 E=3).
constexpr uint8_t kPortA = 0u, kPortB = 1u, kPortC = 2u, kPortE = 3u;

// Assert one channel drives its port's set bit on high and reset bit on low.
void check_channel(uint8_t channel, uint8_t port, uint8_t pin, const char* hi_name,
                   const char* lo_name) {
    using namespace ems::hal;
    out_pins_test_reset_stubs();
    out_pin_write(channel, 1u);
    CHECK_EQ(out_pins_test_bsrr_snapshot(port) & (1u << pin), (1u << pin), hi_name);
    out_pin_write(channel, 0u);
    CHECK_EQ(out_pins_test_bsrr_snapshot(port) & (1u << (pin + 16u)), (1u << (pin + 16u)), lo_name);
}

void test_out_pins_bsrr_vgt6(void) {
    section("out_pins: VGT6 BSRR polarity (INJ PA5/PB3/PB10/PC4, IGN PE9/11/13/14)");
    using namespace ems::hal;

    // INJ: ECU_CH → pino do TIM2 (INJ/IGN têm prioridade de pino)
    check_channel(ECU_CH_INJ1, kPortA, 5u,  "INJ1 high → GPIOA set PA5",  "INJ1 low → GPIOA reset PA5");
    check_channel(ECU_CH_INJ2, kPortB, 3u,  "INJ2 high → GPIOB set PB3",  "INJ2 low → GPIOB reset PB3");
    check_channel(ECU_CH_INJ3, kPortB, 10u, "INJ3 high → GPIOB set PB10", "INJ3 low → GPIOB reset PB10");
    check_channel(ECU_CH_INJ4, kPortC, 4u,  "INJ4 high → GPIOC set PC4",  "INJ4 low → GPIOC reset PC4");
    // IGN: ECU_CH → PE pin (TIM1_CH1-4)
    check_channel(ECU_CH_IGN1, kPortE, 9u,  "IGN1 high → GPIOE set PE9",  "IGN1 low → GPIOE reset PE9");
    check_channel(ECU_CH_IGN2, kPortE, 11u, "IGN2 high → GPIOE set PE11", "IGN2 low → GPIOE reset PE11");
    check_channel(ECU_CH_IGN3, kPortE, 13u, "IGN3 high → GPIOE set PE13", "IGN3 low → GPIOE reset PE13");
    check_channel(ECU_CH_IGN4, kPortE, 14u, "IGN4 high → GPIOE set PE14", "IGN4 low → GPIOE reset PE14");

    // Safe-early: all 8 active-high outputs de-asserted (reset bits written).
    out_pins_test_reset_stubs();
    out_pins_hw_init();
    struct { uint8_t port, pin; const char* name; } outs[8] = {
        {kPortA, 5u, "safe-early: PA5 (INJ1) reset"},  {kPortB, 3u, "safe-early: PB3 (INJ2) reset"},
        {kPortB, 10u, "safe-early: PB10 (INJ3) reset"}, {kPortC, 4u, "safe-early: PC4 (INJ4) reset"},
        {kPortE, 9u, "safe-early: PE9 (IGN1) reset"},  {kPortE, 11u, "safe-early: PE11 (IGN2) reset"},
        {kPortE, 13u, "safe-early: PE13 (IGN3) reset"}, {kPortE, 14u, "safe-early: PE14 (IGN4) reset"},
    };
    for (const auto& o : outs) {
        CHECK_TRUE((out_pins_test_bsrr_snapshot(o.port) & (1u << (o.pin + 16u))) != 0u, o.name);
    }

    // Output compare (hal/out_oc.h): IGN no TIM1_CH1-4, INJ no TIM2_CH1-4, tudo AF1; o PE15
    // (TIM1_BKIN em AF1) não é saída.
    CHECK_EQ(kOutOcMap[ECU_CH_IGN1].tim, kOcTim1, "out_oc VGT6: IGN1 no TIM1");
    CHECK_EQ(kOutOcMap[ECU_CH_IGN1].ch, 1u, "out_oc VGT6: IGN1 = TIM1_CH1 (PE9)");
    CHECK_EQ(kOutOcMap[ECU_CH_IGN4].ch, 4u, "out_oc VGT6: IGN4 = TIM1_CH4 (PE14)");
    CHECK_EQ(kOutOcMap[ECU_CH_IGN4].af, 1u, "out_oc VGT6: IGN4 em AF1");
    CHECK_EQ(kOutOcMap[ECU_CH_INJ1].tim, kOcTim2, "out_oc VGT6: INJ1 no TIM2 (32 bits)");
    CHECK_EQ(kOutOcMap[ECU_CH_INJ1].ch, 1u, "out_oc VGT6: INJ1 = TIM2_CH1 (PA5)");
    CHECK_EQ(kOutOcMap[ECU_CH_INJ2].ch, 2u, "out_oc VGT6: INJ2 = TIM2_CH2 (PB3)");
    CHECK_EQ(kOutOcMap[ECU_CH_INJ3].ch, 3u, "out_oc VGT6: INJ3 = TIM2_CH3 (PB10)");
    CHECK_EQ(kOutOcMap[ECU_CH_INJ4].ch, 4u, "out_oc VGT6: INJ4 = TIM2_CH4 (PC4)");
    for (uint8_t ch = 0u; ch < 8u; ++ch) {
        CHECK_EQ(kOutOcMap[ch].af, 1u, "out_oc VGT6: todas as saídas em AF1");
        CHECK_TRUE(!(kOutBsrrPort[ch] == kOutPortE && kOutBsrrPin[ch] == 15u), "out_oc VGT6: nenhuma saída no PE15");
    }
}

}  // namespace

int main(void) {
    printf("OpenEMS VGT6 out_pins Tests\n");
    printf("============================================================\n");
    test_out_pins_bsrr_vgt6();
    printf("\n============================================================\n");
    printf("VGT6 out_pins: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
