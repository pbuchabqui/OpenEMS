#ifndef ENGINE_ECU_SCHED_H
#define ENGINE_ECU_SCHED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ECU_ACT_INJ_ON       0U
#define ECU_ACT_INJ_OFF      1U
#define ECU_ACT_DWELL_START  2U
#define ECU_ACT_SPARK        3U

#define ECU_PRESYNC_INJ_SIMULTANEOUS    0U
#define ECU_PRESYNC_INJ_SEMI_SEQUENTIAL 1U
#define ECU_PRESYNC_IGN_WASTED_SPARK    0U

#define ECU_PHASE_A    1U
#define ECU_PHASE_B    0U
#define ECU_PHASE_ANY  2U

#define ECU_CH_INJ1   2U
#define ECU_CH_INJ2   3U
#define ECU_CH_INJ3   0U
#define ECU_CH_INJ4   1U
#define ECU_CH_IGN1   7U
#define ECU_CH_IGN2   6U
#define ECU_CH_IGN3   5U
#define ECU_CH_IGN4   4U

// 4 cyl × (DWELL ×2 + SPARK + INJ_ON) = 16 no caso nominal. `table_add` ainda duplica um
// evento cuja janela de armamento cruza o ponto de rebuild (DWELL, SPARK e INJ_ON podem
// ganhar uma cópia), então há folga até 24: com 16 uma partida pré-sync com dwell longo
// estourava a tabela e perdia os eventos do último cilindro (faísca/injeção).
// INJ_OFF e os extras do multi-spark entram na fila quando o evento-pai é armado.
#define ECU_ANGLE_TABLE_SIZE  24U

typedef struct {
    uint16_t offset_x256;  // angle from the arming tooth edge, 1/256 tooth (may span teeth)
    uint8_t tooth_index;   // arming tooth (real tooth 0..57)
    uint8_t channel;
    uint8_t action;
    uint8_t phase_A;
} AngleEvent_t;

#define ECU_SYSTEM_CLOCK_HZ       250000000U
#define ECU_SCHED_CLOCK_HZ        62500000U   // TIM5_CNT: 62.5 MHz, 16 ns/tick
#define ECU_SCHED_TICKS_PER_MS    62500U
// TICKS_PER_US = 62.5 (não inteiro) — usar macro ECU_SCHED_US_TO_TICKS() em vez deste define
#define ECU_SCHED_NS_PER_TICK     16U

extern volatile uint32_t g_late_event_count;
extern volatile uint32_t g_calibration_clamp_count;
extern volatile uint32_t g_cycle_schedule_drop_count;

void ECU_Hardware_Init(void);

/**
 * @brief Força INJ/IGN a saída push-pull LOW o mais cedo possível no boot.
 *
 * PA15 reset = JTDI com pull-up interno → HIGH activa injectores activos-high.
 * PC10/PC11 flutuam e podem subir por pull-ups externos na placa.
 * Chamar logo após clocks GPIO (antes de delays USB / DFU).
 */
void ecu_sched_outputs_safe_early(void);
// Chamar quando ckp_stall_poll() reporta a transição para LOSS_OF_SYNC (sem dentes, o hook por
// dente não roda): limpa fila, dwell pendente e janela de knock.
void ecu_sched_on_stall(void);

// eoi_lead_deg: EOI targeting — ângulo (° BTDC de combustão) em que a
// injecção TERMINA. O início é calculado para trás (SOI = EOI − PW°),
// recuando automaticamente com PW grande. Clampado a [0, 719] em runtime.
// advance in 0.1° BTDC, signed (negative = after TDC), [-20.0, 60.0].
void ecu_sched_commit_calibration_x10(int32_t advance_x10,
                                      uint32_t dwell_ticks,
                                      uint32_t inj_pw_ticks,
                                      uint32_t eoi_lead_deg);
void ecu_sched_set_advance_x10(int32_t advance_x10);
// Per-cylinder retard (knock) in 0.1°, subtracted from the common advance.
// Index = cylinder (same as the knock window). Clamped to 0..30.0°.
void ecu_sched_set_cyl_retard_x10(const uint16_t retard_x10[4]);
void ecu_sched_set_dwell_ticks(uint32_t dwell);
void ecu_sched_set_inj_pw_ticks(uint32_t pw_ticks);
// Pulso por abertura do OUTRO modo de injeção (presync tem 2 aberturas por ciclo, sequencial 1)
// e para qual modo o inj_pw_ticks do commit foi calculado. O scheduler escolhe entre os dois
// no instante de armar, pelo modo em vigor. Chamar antes do commit, a cada tick.
void ecu_sched_set_inj_pw_pair(uint32_t alt_pw_ticks, uint8_t main_is_sequential);
// Par de PW + commit na MESMA seção crítica (o caminho do engine_calc usa este): evita que a ISR veja
// o modo novo com o pulso velho entre as duas chamadas separadas.
void ecu_sched_commit_calibration_pair_x10(int32_t advance_x10, uint32_t dwell_ticks, uint32_t inj_pw_ticks,
                                           uint32_t eoi_lead_deg, uint32_t alt_pw_ticks, uint8_t main_is_sequential);
// Diagnóstico de bancada (comando serial 'k'): custo, em ticks do TIM5 (16 ns), das duas partes do dente do gap
// que rodam dentro da ISR. out = {rebuild_max, rebuild_last, arm0_max, arm0_last}; arm0 = laço que arma os
// eventos do dente 0. O reset zera só os máximos.
void ecu_sched_gap_diag(uint32_t out[4]);
void ecu_sched_gap_diag_reset(void);
void ecu_sched_set_eoi_lead_deg(uint32_t eoi_lead_deg);
void ecu_sched_set_presync_enable(uint8_t enable);
void ecu_sched_set_presync_inj_mode(uint8_t mode);
void ecu_sched_set_presync_inj_auto(uint8_t on);
void ecu_sched_set_presync_ign_mode(uint8_t mode);
void ecu_sched_reset_diagnostic_counters(void);

// Dwell watchdog — chamar do main loop (slot 2ms); compara TIM5_CNT.
// Se uma bobina ficou activa por > 1.4 × dwell_ticks sem evento SPARK,
// força a saída LOW imediatamente para proteger o módulo de ignição.
void ecu_sched_dwell_watchdog(void);
uint32_t ecu_sched_dwell_watchdog_count(void);

// Injector open watchdog — same 2 ms slot. If an injector pin stays HIGH
// beyond 1.2× its queued pulse (36 ms for prime/bench pulses ≤30 ms), force OFF
// and purge pending events for that cylinder (lost INJ_OFF backstop).
void ecu_sched_inj_watchdog(void);
uint32_t ecu_sched_inj_watchdog_count(void);

// Saídas por output compare de hardware (hal/out_oc.h): por canal ECU_CH_*, bordas entregues ao
// comparador (armed), bordas armadas que o pino não tomou (miss), PREARMs que caíram para o despacho
// por software (skip) e saídas em HIGH sem arm de software, soltas pela retaguarda (orphan).
// enabled_mask: bit por canal que está de fato no comparador (0 = BSRR). Protocolo 'o'.
typedef struct {
    uint8_t  enabled_mask;
    uint32_t armed[8];
    uint32_t miss[8];
    uint32_t skip[8];
    uint32_t orphan[8];
} EcuSchedOcDiag;
void ecu_sched_oc_diag(EcuSchedOcDiag* out);
void ecu_sched_oc_diag_reset(void);

// Retaguarda independente do laço principal: dwell + injetor numa chamada. No firmware é
// chamada a cada 1 ms pelo SysTick (ecu_sched_systick_hook), então uma bobina/injetor preso
// é solto mesmo com o laço travado ou sem bordas de CKP (estol no meio do dwell).
void ecu_sched_watchdog_poll(void);

// Multi-spark (MS42 §2.2.3): sparks adicionais por ciclo a baixo RPM.
// count: número de sparks adicionais (0=desabilitado, máx 3).
// inter_dwell_ticks: tempo de dwell entre sparks consecutivos (ticks TIM5).
// atdc_limit_deg: o último spark adicional não pode ultrapassar este ângulo ATDC (default 18°).
void ecu_sched_set_mspark(uint8_t  count,
                          uint32_t inter_dwell_ticks,
                          uint32_t atdc_limit_deg);

// Per-cylinder injection inhibit (MS42 §2.2.5 — corte de cilindros).
// mask: bit 0 = cyl 0, bit 1 = cyl 1, ..., bit 3 = cyl 3.
// Quando o bit está activo, ECU_ACT_INJ_ON é suprimido no canal correspondente.
// ECU_ACT_INJ_OFF passa normalmente (fechar injetor já fechado é inócuo).
// Aplica-se tanto ao modo sequencial como presync.
void ecu_sched_set_inj_inhibit_mask(uint8_t mask);
uint8_t ecu_sched_get_inj_inhibit_mask(void);

// Per-cylinder ignition inhibit (limp spark-cut; production rev-limit is fuel-only).
// mask: bit 0 = cyl 0 … bit 3 = cyl 3.
// Bobina em LOW: descarta o DWELL pendente. Bobina já em HIGH: o dwell acaba
// e a faísca sai no instante programado, mesmo sem SPARK na fila ainda.
void ecu_sched_set_ign_inhibit_mask(uint8_t mask);
uint8_t ecu_sched_get_ign_inhibit_mask(void);
void ecu_sched_fire_prime_pulse(uint32_t pw_us);

// Bench protocol: next commit_calibration applies PW then locks (override=1).
// Prefer this over poking g_inj_pw_override via raw symbol linkage.
void ecu_sched_bench_pw_lock_next_commit(void);
uint8_t ecu_sched_bench_pw_override_state(void);
// Clears the bench PW lock — real ARM firmware has no other unlock path
// besides this (ecu_sched_test_reset() is host-test-only).
void ecu_sched_bench_pw_lock_clear(void);

// ── Protocol / host observability (main-loop / UART only — not ISR hot path) ──

// Last 8 angle-trace samples from the dispatch ring (INJ1/IGN1 edges).
// Wire format for 'G' stays: gap_ts + ring_idx + 8×{ts, high, channel}.
typedef struct {
    uint32_t ts;
    uint8_t  high;
    uint8_t  channel;
} EcuSchedTsSample;

void ecu_sched_get_angle_trace(uint32_t *gap_ts,
                               uint8_t *ring_idx,
                               EcuSchedTsSample out_last8[8]);

// Pin transition counters for all 8 channels: high/low/seq_error interleaved
// as 24×u32 for protocol 'V' (same layout as before).
void ecu_sched_get_pin_counts_u32x24(uint32_t out[24]);

// Scheduler-owned fields used by protocol 'D' (order matches historical diag[]
// slots for these counters — callers still interleave CKP/fuel fields).
typedef struct {
    uint32_t late_event_count;
    uint32_t cycle_schedule_drop_count;
    uint32_t inj1_arm;
    uint32_t seq_calls;
    uint32_t evt_overflow;
    uint32_t clear_all_count;       // g_dbg_clear_all_count
    uint32_t presync_count;
    uint32_t dwell_watchdog_count;
    uint32_t phase_skip;
    uint32_t phase_fire;
    uint32_t evt_inserted;
    uint32_t evt_dispatched;
    uint32_t diag_presync_revs;
    uint32_t diag_seq_revs;
    uint32_t diag_clear_all_count;
} EcuSchedDiagSnapshot;

void ecu_sched_get_diag_snapshot(EcuSchedDiagSnapshot *out);

// Teste de saídas em bancada: pulso único num canal individual (motor parado).
// cyl = 0-3 na ordem INJ1..INJ4 / IGN1..IGN4. pw_us clamp ≤30000; dwell_us
// clamp ≤10000 (o dwell-watchdog fica armado como backstop do SPARK).
void ecu_sched_test_pulse_inj(uint8_t cyl, uint32_t pw_us);
void ecu_sched_test_pulse_ign(uint8_t cyl, uint32_t dwell_us);
// Descarta eventos TIM5 pendentes e leva todos os INJ/IGN ao estado seguro.
void ecu_sched_test_all_outputs_safe(void);

void ecu_sched_evt_dispatch(void);  // called from TIM5 ISR on CC3IF

// Modo de ignição actual: 1 = sequencial (full sync + CMP confirmado),
// 0 = wasted-spark (presync). Reflecte g_knock_sequential. Usado pela
// observabilidade (status bit IGN_SEQUENTIAL) e pelos host tests.
uint8_t ecu_sched_is_sequential(void);
uint8_t ecu_sched_presync_inj_mode(void);

#if defined(EMS_HOST_TEST)
void ecu_sched_test_reset(void);
uint8_t ecu_sched_test_angle_table_size(void);
uint8_t ecu_sched_test_get_angle_event(uint8_t index,
                                       uint8_t *tooth,
                                       uint16_t *offset_x256,
                                       uint8_t *ch,
                                       uint8_t *action,
                                       uint8_t *phase);
int32_t ecu_sched_test_get_advance_x10(void);
uint32_t ecu_sched_test_get_dwell_ticks(void);
uint32_t ecu_sched_test_get_inj_pw_ticks(void);
uint32_t ecu_sched_test_get_eoi_lead_deg(void);
uint32_t ecu_sched_test_get_calibration_clamp_count(void);
uint32_t ecu_sched_test_get_cycle_schedule_drop_count(void);
uint32_t ecu_sched_test_get_late_event_count(void);
void     ecu_sched_test_reset_ccr(void) noexcept;   // drop queue + zero TIM5 CCR3
uint8_t  ecu_sched_test_get_mspark_count(void);
uint32_t ecu_sched_test_get_mspark_inter_dwell_ticks(void);
// TIM5 event-queue accessors
uint8_t  ecu_sched_test_get_evt_count(void) noexcept;
void     ecu_sched_test_drop_queued_events(void) noexcept;   // esvazia a fila sem tocar nos pinos
uint32_t ecu_sched_test_get_tim5_ccr3(void)  noexcept;
void     ecu_sched_test_set_tim5_cnt(uint32_t v) noexcept;
// Queue peeks for golden timestamp / channel identity tests (index 0 = earliest).
uint8_t  ecu_sched_test_get_evt(uint8_t index,
                                uint32_t *ts,
                                uint8_t *channel,
                                uint8_t *high) noexcept;
// Contadores de revoluções por modo — validam a transição presync↔sequencial.
uint32_t ecu_sched_test_get_presync_revs(void);
uint32_t ecu_sched_test_get_seq_revs(void);
// Nível do pino de ignição do cilindro: 0 = LOW, 1 = HIGH, 0xFF = inválido.
uint8_t ecu_sched_test_ign_pin_level(uint8_t cyl) noexcept;
// Enfileira a subida do dwell no futuro, sem mexer no pino.
bool    ecu_sched_test_queue_dwell(uint8_t cyl, uint32_t delay_us) noexcept;
// Insere uma borda crua (ts absoluto do TIM5); saídas no comparador passam pelo PREARM.
void    ecu_sched_test_insert_evt(uint32_t ts, uint8_t channel, uint8_t high) noexcept;
#endif

#ifdef __cplusplus
}
#endif

#endif
