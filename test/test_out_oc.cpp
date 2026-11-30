/**
 * @file test/test_out_oc.cpp
 * INJ/IGN por output compare de hardware (hal/out_oc.h): tabela por canal, modelo
 * de host dos comparadores e, a partir do scheduler, PREARM/COMMIT e a invariante
 * "cancelar nunca liga uma saída" (docs/output_compare_plan.md).
 */
#include "test/harness.h"

#include <cstdint>

#include "engine/ecu_sched.h"
#include "hal/out_oc.h"

using namespace ems::hal;

// Host = tabelas do RGT6: IGN no TIM8 (CH1–4), INJ1/INJ2 no TIM2, INJ3/INJ4 sem timer.
void test_out_oc_table_and_enable_mask(void) {
    CHECK_EQ(kOutOcMap[ECU_CH_IGN1].tim, kOcTim8, "out_oc: IGN1 no TIM8 (RGT6)");
    CHECK_EQ(kOutOcMap[ECU_CH_IGN1].ch, 1U, "out_oc: IGN1 = TIM8_CH1");
    CHECK_EQ(kOutOcMap[ECU_CH_IGN4].ch, 4U, "out_oc: IGN4 = TIM8_CH4");
    CHECK_EQ(kOutOcMap[ECU_CH_INJ1].tim, kOcTim2, "out_oc: INJ1 no TIM2 (PA15)");
    CHECK_EQ(kOutOcMap[ECU_CH_INJ3].tim, kOcTimNone, "out_oc: INJ3 (PC10) sem timer");
    CHECK_TRUE(out_oc_is_32bit(ECU_CH_INJ2), "out_oc: TIM2 é 32 bits");
    CHECK_FALSE(out_oc_is_32bit(ECU_CH_IGN2), "out_oc: TIM8 é 16 bits");

    out_oc_host::reset();
    CHECK_EQ(out_oc_hw_init(), 0U, "out_oc: modelo desligado -> nenhum canal em hardware");
    out_oc_host::model_mask = 0xFFU;
    const uint8_t m = out_oc_hw_init();
    CHECK_EQ(m, static_cast<uint8_t>(0xFFU & ~((1U << ECU_CH_INJ3) | (1U << ECU_CH_INJ4))),
             "out_oc: canal sem timer nunca entra no mapa habilitado");
    CHECK_FALSE(out_oc_on(ECU_CH_INJ3), "out_oc: INJ3 fica no BSRR");
    out_oc_host::reset();
}

void test_out_oc_model_fires_in_time_order(void) {
    out_oc_host::reset();
    out_oc_host::model_mask = 0xFFU;
    (void)out_oc_hw_init();
    out_oc_arm(ECU_CH_IGN1, 1U, 1000U);
    out_oc_arm(ECU_CH_INJ1, 1U, 900U);
    out_oc_arm(ECU_CH_INJ3, 1U, 950U);   // sem timer: ignorado
    out_oc_host::advance(0U, 920U);
    CHECK_EQ(out_oc_pin_level(ECU_CH_INJ1), 1U, "out_oc: INJ1 sobe no tick 900");
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 0U, "out_oc: IGN1 ainda não (1000 > 920)");
    CHECK_EQ(out_oc_pin_level(ECU_CH_INJ3), 0U, "out_oc: canal sem timer não é armado");
    out_oc_force(ECU_CH_IGN1, 0U);       // força cancela o armamento pendente
    out_oc_host::advance(920U, 2000U);
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 0U, "out_oc: force cancela a correspondência");
    out_oc_host::reset();
}
