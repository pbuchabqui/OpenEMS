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

// ── Scheduler com o modelo dos comparadores ────────────────────────────────
namespace {

uint32_t g_now = 0U;
constexpr uint32_t kPrearm = 6250U;  // 100 µs

void oc_setup(uint8_t model_mask) {
    ecu_sched_test_reset();
    out_oc_host::model_mask = model_mask;
    (void)out_oc_hw_init();
    g_now = 1000000U;
    ecu_sched_test_set_tim5_cnt(g_now);
    ecu_sched_test_all_outputs_safe();   // estado conhecido: tudo LOW (contadores: usar deltas)
    ecu_sched_set_inj_inhibit_mask(0x00U);
    ecu_sched_set_ign_inhibit_mask(0x00U);
}

// Avança o tempo: primeiro o hardware (bordas no tick), depois o despacho do TIM5.
void oc_step(uint32_t to, bool dispatch = true) {
    out_oc_host::advance(g_now, to);
    g_now = to;
    ecu_sched_test_set_tim5_cnt(g_now);
    if (dispatch) { ecu_sched_evt_dispatch(); }
}

// Percorre uma borda como no alvo: PREARM, véspera do tick (o host executa a cabeça até 16 ticks
// antes; no alvo há a espera curta) e a ISR atrasada `late` ticks depois do tick.
void oc_through(uint32_t edge, uint32_t late = 1250U) {
    oc_step(edge - kPrearm);
    oc_step(edge - 20U);
    oc_step(edge + late);
}

uint32_t pin_high_count(uint8_t ch) {
    uint32_t v[24];
    ecu_sched_get_pin_counts_u32x24(v);
    return v[kOutChToPinIdx[ch] * 3U + 0U];
}

uint32_t pin_low_count(uint8_t ch) {
    uint32_t v[24];
    ecu_sched_get_pin_counts_u32x24(v);
    return v[kOutChToPinIdx[ch] * 3U + 1U];
}

EcuSchedOcDiag oc_diag() {
    EcuSchedOcDiag d{};
    ecu_sched_oc_diag(&d);
    return d;
}

// Registra o instante de cada borda do modelo (o "pino").
uint32_t g_edge_ts[8] = {};
uint8_t g_edge_n[8] = {};
void edge_rec(uint8_t ch, uint8_t, uint32_t ts) { g_edge_ts[ch] = ts; ++g_edge_n[ch]; }

}  // namespace

void test_out_oc_sched_edge_on_tick(void) {
    oc_setup(0xFFU);
    out_oc_host::edge_hook = edge_rec;
    for (uint8_t i = 0U; i < 8U; ++i) { g_edge_ts[i] = 0U; g_edge_n[i] = 0U; }
    const uint32_t t_ign = g_now + 20000U;
    const uint32_t t_inj = g_now + 30000U;
    ecu_sched_test_insert_evt(t_ign, ECU_CH_IGN1, 1U);
    ecu_sched_test_insert_evt(t_inj, ECU_CH_INJ1, 1U);
    const uint32_t h0 = pin_high_count(ECU_CH_IGN1);
    oc_step(t_ign - kPrearm);
    CHECK_EQ(oc_diag().armed[ECU_CH_IGN1], 1U, "oc sched: PREARM entrega o DWELL ao comparador");
    oc_step(t_ign - 20U);
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 0U, "oc sched: bobina ainda LOW antes do tick");
    // ISR atrasada 20 µs (gap): o pino sobe no tick, o COMMIT vem depois.
    oc_step(t_ign + 1250U);
    CHECK_EQ(g_edge_ts[ECU_CH_IGN1], t_ign, "oc sched: IGN sobe no tick exato apesar da ISR atrasada");
    CHECK_EQ(pin_high_count(ECU_CH_IGN1) - h0, 1U, "oc sched: COMMIT registra a borda");
    oc_through(t_inj);
    CHECK_EQ(g_edge_ts[ECU_CH_INJ1], t_inj, "oc sched: INJ1 (TIM2) abre no tick exato");
    const EcuSchedOcDiag d = oc_diag();
    CHECK_EQ(d.miss[ECU_CH_IGN1] + d.miss[ECU_CH_INJ1], 0U, "oc sched: nenhuma borda perdida");
    CHECK_EQ(d.skip[ECU_CH_IGN1] + d.skip[ECU_CH_INJ1], 0U, "oc sched: nenhum fallback");
    CHECK_EQ(d.enabled_mask, static_cast<uint8_t>(0xFCU), "oc sched: diag mostra o mapa habilitado");
}

void test_out_oc_sched_fallbacks(void) {
    // Canal ocupado: duas bordas do mesmo canal a 16 µs uma da outra (< PREARM).
    oc_setup(0xFFU);
    const uint32_t t1 = g_now + 20000U;
    ecu_sched_test_insert_evt(t1, ECU_CH_IGN2, 1U);
    ecu_sched_test_insert_evt(t1 + 1000U, ECU_CH_IGN2, 0U);
    const uint32_t l2 = pin_low_count(ECU_CH_IGN2);
    oc_through(t1);
    oc_step(t1 + 2000U);
    EcuSchedOcDiag d = oc_diag();
    CHECK_EQ(d.armed[ECU_CH_IGN2], 1U, "oc fallback: a 1a borda vai ao comparador");
    CHECK_EQ(d.skip[ECU_CH_IGN2], 1U, "oc fallback: canal ocupado -> 2a borda por software");
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN2), 0U, "oc fallback: a borda por software ainda acontece");
    CHECK_EQ(pin_low_count(ECU_CH_IGN2) - l2, 1U, "oc fallback: SPARK registrado");

    // Antecedência curta (< 2 µs): o PREARM roda na hora e não arma.
    oc_setup(0xFFU);
    ecu_sched_test_insert_evt(g_now + 50U, ECU_CH_IGN3, 1U);
    d = oc_diag();
    CHECK_EQ(d.skip[ECU_CH_IGN3], 1U, "oc fallback: antecedência < 2 µs vai para o software");
    CHECK_EQ(d.armed[ECU_CH_IGN3], 0U, "oc fallback: nada armado");

    // Canal sem timer (INJ3 no RGT6): evento único, BSRR no instante.
    oc_setup(0xFFU);
    const uint32_t t3 = g_now + 20000U;
    const uint32_t h3 = pin_high_count(ECU_CH_INJ3);
    ecu_sched_test_insert_evt(t3, ECU_CH_INJ3, 1U);
    CHECK_EQ(ecu_sched_test_get_tim5_ccr3(), t3, "oc fallback: canal sem timer agenda na própria borda");
    oc_step(t3);
    CHECK_EQ(pin_high_count(ECU_CH_INJ3) - h3, 1U, "oc fallback: INJ3 sobe pelo BSRR");
    CHECK_EQ(oc_diag().armed[ECU_CH_INJ3] + oc_diag().skip[ECU_CH_INJ3], 0U,
             "oc fallback: canal sem timer não conta armed/skip");
}

void test_out_oc_sched_switch_off_is_bsrr(void) {
    oc_setup(0x00U);   // interruptores desligados: mesmo caminho de hoje
    const uint32_t t = g_now + 20000U;
    const uint32_t h0 = pin_high_count(ECU_CH_IGN1);
    ecu_sched_test_insert_evt(t, ECU_CH_IGN1, 1U);
    CHECK_EQ(ecu_sched_test_get_tim5_ccr3(), t, "oc off: sem PREARM, CCR3 na própria borda");
    oc_step(t);
    CHECK_EQ(pin_high_count(ECU_CH_IGN1) - h0, 1U, "oc off: borda pelo BSRR");
    CHECK_EQ(oc_diag().armed[ECU_CH_IGN1], 0U, "oc off: nada vai ao comparador");
    CHECK_EQ(oc_diag().enabled_mask, 0U, "oc off: diag mostra mapa vazio");
}

void test_out_oc_sched_purge_armed_assert(void) {
    // DWELL armado e ainda não correspondido; inibição de ignição na bobina parada -> LOW, sem match pendente.
    oc_setup(0xFFU);
    const uint32_t t = g_now + 20000U;
    const uint32_t hp = pin_high_count(ECU_CH_IGN1);
    ecu_sched_test_insert_evt(t, ECU_CH_IGN1, 1U);
    oc_step(t - kPrearm);
    CHECK_EQ(out_oc_host::armed[ECU_CH_IGN1], 1U, "oc purge: DWELL armado no comparador");
    ecu_sched_set_ign_inhibit_mask(0x01U);
    CHECK_EQ(out_oc_host::armed[ECU_CH_IGN1], 0U, "oc purge: armamento cancelado");
    oc_step(t + 5000U);
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 0U, "oc purge: bobina nunca sobe");
    CHECK_EQ(pin_high_count(ECU_CH_IGN1) - hp, 0U, "oc purge: nenhuma borda registrada");

    // INJ_ON armado; corte de combustível no cilindro -> LOW, sem match pendente.
    oc_setup(0xFFU);
    const uint32_t ti = g_now + 20000U;
    ecu_sched_test_insert_evt(ti, ECU_CH_INJ1, 1U);
    oc_step(ti - kPrearm);
    ecu_sched_set_inj_inhibit_mask(0x01U);
    oc_step(ti + 5000U);
    CHECK_EQ(out_oc_pin_level(ECU_CH_INJ1), 0U, "oc purge: injetor inibido nunca abre");
    CHECK_EQ(out_oc_host::armed[ECU_CH_INJ1], 0U, "oc purge: sem match pendente no TIM2");
}

void test_out_oc_sched_cancel_after_match(void) {
    // SPARK já correspondido no hardware, COMMIT ainda não rodou; clear de segurança:
    // a bobina fica LOW e nunca volta a HIGH.
    oc_setup(0xFFU);
    const uint32_t hc = pin_high_count(ECU_CH_IGN1);
    ecu_sched_test_pulse_ign(0U, 3000U);              // IGN1 HIGH agora; SPARK em +3 ms
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 1U, "oc cancel: dwell forçado HIGH");
    const uint32_t t_spark = g_now + 187500U;
    oc_step(t_spark - kPrearm);
    CHECK_EQ(out_oc_host::armed[ECU_CH_IGN1], 1U, "oc cancel: SPARK armado");
    oc_step(t_spark + 10U, false);                    // match aconteceu, ISR ainda não
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 0U, "oc cancel: faísca no tick");
    ecu_sched_test_all_outputs_safe();
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 0U, "oc cancel: continua LOW depois do clear");
    oc_step(t_spark + 200000U);
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 0U, "oc cancel: nunca volta a HIGH");
    CHECK_EQ(pin_high_count(ECU_CH_IGN1) - hc, 1U, "oc cancel: só a subida do dwell registrada");
}

void test_out_oc_sched_keep_charging_coil(void) {
    // Bobina carregando com o SPARK armado; um 2o SPARK (multi-spark) na fila. Inibir a bobina descarta
    // o 2o e mantém o armado: a bobina fica HIGH até a faísca sair no tick.
    oc_setup(0xFFU);
    out_oc_host::edge_hook = edge_rec;
    for (uint8_t i = 0U; i < 8U; ++i) { g_edge_ts[i] = 0U; g_edge_n[i] = 0U; }
    ecu_sched_test_pulse_ign(0U, 3000U);
    const uint32_t t_spark = g_now + 187500U;
    ecu_sched_test_insert_evt(t_spark + 31250U, ECU_CH_IGN1, 0U);   // 2o SPARK +0,5 ms
    oc_step(t_spark - kPrearm);
    ecu_sched_set_ign_inhibit_mask(0x01U);
    oc_step(t_spark - 20U);
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN1), 1U, "oc keep: bobina carregando não é solta antes da hora");
    CHECK_EQ(out_oc_host::armed[ECU_CH_IGN1], 1U, "oc keep: SPARK armado mantido");
    oc_step(t_spark + 1250U);
    CHECK_EQ(g_edge_ts[ECU_CH_IGN1], t_spark, "oc keep: faísca no tick programado");
    CHECK_EQ(oc_diag().miss[ECU_CH_IGN1], 0U, "oc keep: sem miss");
    oc_step(t_spark + 100000U);
    CHECK_EQ(g_edge_n[ECU_CH_IGN1], 1U, "oc keep: o 2o SPARK foi descartado (uma borda só)");
}

void test_out_oc_sched_drop_unarmed(void) {
    // Evento nunca armado descartado: nenhuma transição registrada, pino intocado.
    oc_setup(0xFFU);
    const uint32_t h0 = pin_high_count(ECU_CH_IGN4);
    const uint32_t l0 = pin_low_count(ECU_CH_IGN4);
    ecu_sched_test_insert_evt(g_now + 200000U, ECU_CH_IGN4, 1U);
    ecu_sched_test_drop_queued_events();
    oc_step(g_now + 400000U);
    CHECK_EQ(pin_high_count(ECU_CH_IGN4), h0, "oc drop: sem subida registrada");
    CHECK_EQ(pin_low_count(ECU_CH_IGN4), l0, "oc drop: sem descida registrada");
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN4), 0U, "oc drop: pino intocado");
}

void test_out_oc_sched_orphan_backstop(void) {
    // COMMIT perdido: o comparador subiu a bobina e nada de software a armou. Dois polls -> LOW.
    oc_setup(0xFFU);
    out_oc_arm(ECU_CH_IGN2, 1U, g_now + 100U);
    oc_step(g_now + 200U, false);
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN2), 1U, "oc orphan: pino HIGH sem arm de software");
    ecu_sched_watchdog_poll();
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN2), 1U, "oc orphan: 1 poll não basta (janela match->COMMIT)");
    oc_step(g_now + 62500U, false);
    ecu_sched_watchdog_poll();
    CHECK_EQ(out_oc_pin_level(ECU_CH_IGN2), 0U, "oc orphan: 2o poll força LOW");
    CHECK_EQ(oc_diag().orphan[ECU_CH_IGN2], 1U, "oc orphan: contado");
}

void test_out_oc_sched_prime_and_test_pulse(void) {
    oc_setup(0xFFU);
    out_oc_host::edge_hook = edge_rec;
    for (uint8_t i = 0U; i < 8U; ++i) { g_edge_ts[i] = 0U; g_edge_n[i] = 0U; }
    const uint32_t h3 = pin_high_count(ECU_CH_INJ3);
    const uint32_t l3 = pin_low_count(ECU_CH_INJ3);
    ecu_sched_fire_prime_pulse(2000U);                 // 4 injetores ON agora, OFF em +2 ms
    const uint32_t t_off = g_now + 125000U;
    CHECK_EQ(out_oc_pin_level(ECU_CH_INJ1), 1U, "oc prime: INJ1 (TIM2) aberto por force");
    CHECK_EQ(pin_high_count(ECU_CH_INJ3) - h3, 1U, "oc prime: INJ3 (BSRR) aberto");
    oc_through(t_off);
    CHECK_EQ(g_edge_ts[ECU_CH_INJ1], t_off, "oc prime: INJ1 fecha no tick");
    CHECK_EQ(pin_low_count(ECU_CH_INJ3) - l3, 1U, "oc prime: INJ3 fecha pelo BSRR");
    CHECK_EQ(oc_diag().miss[ECU_CH_INJ1], 0U, "oc prime: sem miss");

    ecu_sched_test_pulse_inj(1U, 1000U);               // INJ2 (TIM2_CH2)
    const uint32_t t2 = g_now + 62500U;
    oc_through(t2);
    CHECK_EQ(g_edge_ts[ECU_CH_INJ2], t2, "oc test pulse: INJ2 fecha no tick");
}
