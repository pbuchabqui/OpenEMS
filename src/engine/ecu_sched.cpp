#include "engine/ecu_sched.h"
#include "engine/ecu_sched_internal.h"
#include "drv/ckp.h"
#include "engine/engine_config.h"
#include "engine/constants.h"
#include "engine/knock.h"
#include "engine/calibration.h"
#include "engine/quick_crank.h"
#include "hal/board_pinout.h"
#include "hal/out_pins.h"
#include "hal/out_oc.h"
#include "hal/critical_section.h"
#if !defined(EMS_HOST_TEST)
#include "hal/regs.h"
#endif

namespace si = ems::engine::sched_internal;

#include <stddef.h>
#include <stdint.h>

#if defined(EMS_HOST_TEST)
// Host: the single simulated TIM5 (hal/host/tim5_host.h). GPIO lives in hal/out_pins.
#define TIM_SR_CC3IF 0x8U
#define TIM_DIER_CC3IE (1U << 3)

#include "hal/host/tim5_host.h"
#define TIM5_CCR3   ems_test_tim5_ccr3
#define TIM5_SR     ems_test_tim5_sr
#define TIM5_DIER   ems_test_tim5_dier
#define TIM5_CNT    ems_test_tim5_cnt
#endif

#define ECU_CHANNELS      8U
#define ECU_IGN_CH_FIRST  4U
#define ECU_CYCLE_DEG     720U
#define STM32_MIN_COMPARE_LEAD_TICKS 125U  // 2 µs @ 62.5 MHz

// Verificações de consistência do clock em tempo de compilação.
// Scheduler usa TIM5_CNT (32-bit, 62.5 MHz, 16 ns/tick).
static_assert(ECU_SCHED_CLOCK_HZ == 62500000U,
    "ECU_SCHED_CLOCK_HZ deve ser 62 500 000 Hz (16 ns/tick)");
static_assert(ECU_SCHED_NS_PER_TICK == 16U,
    "ECU_SCHED_NS_PER_TICK deve ser 16 ns @ 62.5 MHz");
// TICKS_PER_US = 62.5 (não-inteiro) — usar macro ECU_SCHED_US_TO_TICKS() para
// conversão exacta de µs para ticks sem truncamento.
#define ECU_SCHED_US_TO_TICKS(us) ((us) * 125U / 2U)
#define TOOTH_NS_TO_SCHED(ns) ((uint32_t)((ns) / ECU_SCHED_NS_PER_TICK))

// Pin-metric index — alias of hal/out_pins.h single source.
#define k_ch_to_pin_idx ems::hal::kOutChToPinIdx

// Inhibit mask bit for INJ/IGN channels (cyl 0..3). Indexed by ECU_CH_* for 0..3 / 4..7.
static constexpr uint8_t k_inj_ch_to_bit[8] = {
    (1U << 2), (1U << 3), (1U << 0), (1U << 1), 0U, 0U, 0U, 0U
};
static constexpr uint8_t k_ign_ch_to_bit[8] = {
    0U, 0U, 0U, 0U, (1U << 3), (1U << 2), (1U << 1), (1U << 0)
};

// Angle table lives in ecu_sched_angle.cpp (cold builders). Aliases for local use.
// Hot path reads si::g_angle_table* at tooth time only.

volatile uint32_t g_late_event_count = 0U;
volatile uint32_t g_calibration_clamp_count = 0U;
volatile uint32_t g_cycle_schedule_drop_count = 0U;

// ── Dwell watchdog (MS42 §2.2.2.1.3 — TD × 1.4) ──────────────────────────
// Escrito pela ISR (arm_channel), lido pelo main loop (ecu_sched_dwell_watchdog).
// volatile necessário: compilador não pode cachear em registo entre os dois contextos.
static volatile uint32_t g_dwell_arm_tick[4]  = {0U, 0U, 0U, 0U};  // TIM5_CNT no arm de DWELL_START; 0 = inactivo
// SYNC-5: dwell efetivamente usado no armamento (não o corrente na conclusão do pulso).
static volatile uint32_t g_dwell_arm_dur[4]   = {0U, 0U, 0U, 0U};
static volatile uint32_t g_dwell_wdog_ticks[4] = {0U, 0U, 0U, 0U};  // 1.4 × dwell_ticks no momento do arm
static volatile uint32_t g_dwell_watchdog_count = 0U;

// ── Injector open watchdog (lost INJ_OFF / queue overflow backstop) ────────
// pin_idx 0..3 = INJ1..4. Arm on pin HIGH; release on pin LOW / trip.
// Timeout: 1.2 × the queued pulse (min 2 ms) for angle-armed pulses; 36 ms
// for force_output/prime/bench pulses (those clamp at 30 ms).
static volatile uint32_t g_inj_open_tick[4]   = {0U, 0U, 0U, 0U};
// SYNC-5: PW efetivamente usado no armamento (não o corrente na conclusão do pulso).
static volatile uint32_t g_inj_arm_pw[4]      = {0U, 0U, 0U, 0U};
static volatile uint32_t g_inj_wdog_ticks[4]  = {0U, 0U, 0U, 0U};
static volatile uint32_t g_inj_watchdog_count = 0U;
static constexpr uint32_t kInjOpenWdogHardTicks = ECU_SCHED_US_TO_TICKS(36000U);

// ── Per-cylinder inhibit masks (MS42 §2.2.5) ──────────────────────────────
// Escrito pelo main loop, lido pela ISR (arm_channel). bit N = cilindro N.
static volatile uint8_t g_inj_inhibit_mask = 0U;
// Ignition inhibit: suprime ECU_ACT_DWELL_START → bobina não carrega → sem faísca.
// Usado pelo soft rev limiter por ignição (retardo + corte alternado de cilindros).
static volatile uint8_t g_ign_inhibit_mask = 0U;

// ── Multi-spark (MS42 §2.2.3) ──────────────────────────────────────────────
// count=0 desabilitado. Valores escritos por ecu_sched_set_mspark() (main loop),
// lidos por Calculate_Sequential_Cycle() (ISR context via tooth hook).

// ── Contadores de diagnóstico (cranking, mode switches) ─────────────────────
volatile uint32_t g_diag_presync_revs = 0U;    // revoluções em modo presync
volatile uint32_t g_diag_seq_revs = 0U;        // revoluções em modo sequencial
volatile uint32_t g_diag_prime_fired = 0U;     // prime pulse disparado
volatile uint32_t g_diag_clear_all_count = 0U; // clear_all_events calls (non-init)
volatile uint32_t g_diag_unsync_teeth_peak = 0U; // pico de dentes sem sync

// Shared with ecu_sched_angle.cpp (cold builders) — see ecu_sched_internal.h
namespace ems::engine::sched_internal {
volatile uint8_t  g_mspark_count            = 0U;
volatile uint32_t g_mspark_inter_dwell_ticks = 0U;
volatile uint32_t g_mspark_atdc_limit_deg    = 18U;
volatile int32_t  g_advance_x10 = 100;
volatile int16_t  g_cyl_retard_x10[4] = {0, 0, 0, 0};
volatile uint32_t g_dwell_ticks = 187500U;  // 3 ms @ 62.5 MHz
// Default 0 until first main commit — avoids angular fuel with default PW
// between first CKP edges and the first 2 ms policy tick (inhibit may still be 0).
volatile uint32_t g_inj_pw_ticks = 0U;
volatile uint32_t g_inj_pw_alt_ticks = 0U;
volatile uint8_t  g_inj_pw_main_seq = 0xFFU;
volatile uint32_t g_eoi_lead_deg = 355U;
volatile uint8_t  g_presync_inj_mode = ECU_PRESYNC_INJ_SEMI_SEQUENTIAL;
volatile uint8_t  g_knock_sequential = 0U;
volatile uint32_t g_pw_duty_clamp_count = 0U;
}  // namespace ems::engine::sched_internal

// Local-only runtime state (hot façade; not needed by angle builders)
volatile uint8_t g_inj_pw_override = 0U;  // 1=lock si::g_inj_pw_ticks, ignore main loop writes
// EOI targeting notes: builders use si::g_eoi_lead_deg (shared).
static volatile uint8_t g_presync_enable = 1U;
static volatile uint8_t g_presync_inj_auto = 1U;
static volatile uint8_t g_presync_ign_mode = ECU_PRESYNC_IGN_WASTED_SPARK;
static volatile uint8_t g_hook_prev_valid = 0U;
static volatile uint16_t g_hook_prev_tooth = 0U;
static volatile uint8_t g_cmp_phase_seen = 0U;
volatile uint32_t g_dbg_clear_all_count = 0U;
volatile uint32_t g_dbg_presync_count = 0U;
volatile uint32_t g_dbg_phase_skip = 0U;
volatile uint32_t g_dbg_phase_fire = 0U;
volatile uint32_t g_dbg_seq_calls = 0U;
// Custo (ticks do TIM5, 16 ns) das duas partes do dente do gap que rodam dentro da ISR: o rebuild da tabela
// angular e o laço que arma os eventos do dente 0. Só diagnóstico de bancada (comando serial 'k').
volatile uint32_t g_gap_rebuild_max = 0U, g_gap_rebuild_last = 0U;
volatile uint32_t g_gap_arm0_max = 0U, g_gap_arm0_last = 0U;
volatile uint32_t g_dbg_inj1_arm = 0U;  // arm_channel calls for INJ1
volatile uint32_t g_dbg_ign1_arm = 0U;  // arm_channel calls for IGN1

// ── Absolute-timestamp event scheduler (TIM5_CH3 dispatcher) ────────────
// Events are timestamped in the TIM5 32-bit domain (62.5 MHz = 16 ns/tick).
// The next event's key is loaded into TIM5_CCR3. When CNT matches, the TIM5
// ISR fires, executes the head and loads the next event.
//
// Outputs on a hardware compare channel (hal/out_oc.h, OEM style) take two
// phases per edge: PREARM, kOcPrearmTicks before the edge, hands the edge to
// the channel ("set/clear on match" at the exact tick); COMMIT at the edge
// forces the same level and does the bookkeeping. The pin therefore moves on
// the hardware tick, not after ISR latency; a missed or skipped arm degrades
// to the software timing of COMMIT. Channels without a timer (or with the
// switch off) are a single NORMAL event: GPIO BSRR at the edge, as before.

// Must hold a full tooth burst under multi-spark presync (wasted: 4 coils ×
// (1 primary + up to 3 extra) × 2 actions ≈ 32) plus concurrent inj edges.
// Match angle-table margin so arm_channel does not drop de-asserts under load.
#define EVT_QUEUE_SIZE 48U
static_assert(EVT_QUEUE_SIZE >= ECU_ANGLE_TABLE_SIZE,
              "event queue must cover a full angle-table tooth burst");

enum : uint8_t {
    kEvtNormal   = 0U,   // GPIO at `key` (= timestamp)
    kEvtPrearm   = 1U,   // load the compare channel for `timestamp`
    kEvtCommit   = 2U,   // force level at `timestamp` (no HW arm)
    kEvtCommitHw = 3U,   // force level at `timestamp` (HW armed)
};

// 100 µs: ≫ TIM5 ISR latency (≤ ~21 µs measured on the gap), ≪ the 16-bit
// compare window (1.05 ms). An injector pulse shorter than this finds its
// channel still busy at the OFF prearm and falls back to software (counted
// in skip): expected, not a fault.
static constexpr uint32_t kOcPrearmTicks = ECU_SCHED_US_TO_TICKS(100U);
static constexpr int32_t kOcMinLeadTicks = 125;            // 2 µs: compare write lands first
static constexpr int32_t kOcMax16LeadTicks = 0xFFFF - 256;  // 16-bit compare: stay inside one wrap
static_assert(static_cast<int32_t>(kOcPrearmTicks) < kOcMax16LeadTicks,
              "prearm lead must fit the 16-bit compare window");

struct SchedEvent {
    uint32_t key;         // TIM5 tick the dispatcher acts at (queue order)
    uint32_t timestamp;   // TIM5 tick of the output edge
    uint8_t  channel;     // ECU_CH_INJ1..IGN4
    uint8_t  high;        // 1=ON/DWELL, 0=OFF/SPARK
    uint8_t  valid;
    uint8_t  phase;       // kEvt*
};

static SchedEvent g_evt_queue[EVT_QUEUE_SIZE];
static volatile uint8_t g_evt_count = 0U;
static volatile uint8_t g_evt_armed = 0U;  // 1 if CCR3 is loaded with next event
volatile uint32_t g_dbg_evt_dispatched = 0U;
volatile uint32_t g_dbg_evt_inserted = 0U;
volatile uint32_t g_dbg_evt_overflow = 0U;

// Compare channel in use, per ECU_CH_*: armed for g_oc_ts[ch] until its COMMIT,
// a force on that channel, or a release (evt_release_hw).
static volatile uint8_t  g_oc_busy[8] = {};
static volatile uint32_t g_oc_ts[8] = {};
// Diagnostics (protocol 'o'): edges handed to the compare, armed edges the pin
// did not take, PREARMs that fell back to software, HIGH pins with no arm.
volatile uint32_t g_oc_armed[8] = {};
volatile uint32_t g_oc_miss[8] = {};
volatile uint32_t g_oc_skip[8] = {};
volatile uint32_t g_oc_orphan[8] = {};
static uint8_t g_oc_orphan_seen[8] = {};

// Timestamp capture ring for angle measurement (INJ1 ON/OFF)
#define TS_RING_SIZE 32U
struct TsEntry { uint32_t ts; uint8_t high; uint8_t channel; uint8_t _pad[2]; };
static_assert(sizeof(TsEntry) == 8U, "TsEntry wire layout is 8 bytes for protocol 'G'");
volatile TsEntry g_ts_ring[TS_RING_SIZE];
volatile uint8_t g_ts_ring_idx = 0U;
// Gap timestamp from CKP (written by tooth hook at rev boundary)
volatile uint32_t g_last_gap_ts = 0U;

// GPIO BSRR: tables + inline write in hal/out_pins.h (hot path, no LTO required).
// A channel on its compare also gets the timer forced to the same level: in AF
// mode that is what moves the pin (and it cancels any pending match); the BSRR
// write only touches ODR there.
static inline void gpio_set_pin(uint8_t channel, uint8_t high) {
    ems::hal::out_pin_write(channel, high);
    if (ems::hal::out_oc_on(channel)) {
        ems::hal::out_oc_force(channel, high);
        g_oc_busy[channel] = 0U;
    }
}

static inline void pin_transition(uint8_t idx, uint8_t high, uint8_t is_safe_state = 0U);
static inline uint8_t channel_pin_idx(uint8_t ch) {
    return (ch < 8U) ? k_ch_to_pin_idx[ch] : 0xFFU;
}

// 1 if `e` is the edge currently armed on its compare channel.
static inline bool evt_is_hw_armed(const SchedEvent& e) {
    return e.phase == kEvtCommitHw && e.channel < 8U &&
           g_oc_busy[e.channel] != 0U && g_oc_ts[e.channel] == e.timestamp;
}

// A queued edge is leaving the queue without its COMMIT. Only the edge armed
// on the compare touches the pin, and never towards HIGH:
//   - match already happened (pin at target, or the tick is ≥ 2 past — the
//     offset is ±1 tick) → record the transition the hardware made;
//   - not yet, and it is an assert (ON/DWELL) → force LOW (no charge without
//     its COMMIT);
//   - not yet, and it is a de-assert (OFF/SPARK) → force LOW (safe paths only:
//     callers that keep a charging coil never remove its armed de-assert).
static void evt_release_hw(const SchedEvent& e)
{
    if (!evt_is_hw_armed(e)) { return; }
    const uint8_t ch = static_cast<uint8_t>(e.channel & 7U);   // < 8 (evt_is_hw_armed); o mask cala o -Warray-bounds
    const bool matched = (ems::hal::out_oc_pin_level(ch) == e.high) ||
                         ((int32_t)(TIM5_CNT - e.timestamp) >= 2);
    g_oc_busy[ch] = 0U;
    const uint8_t idx = channel_pin_idx(ch);
    if (matched) {
        if (idx != 0xFFU) { pin_transition(idx, e.high, 1U); }
        return;
    }
    ems::hal::out_oc_force(ch, 0U);
    ems::hal::out_pin_write(ch, 0U);
}

// Remove queue slot i (no execution). Caller holds the critical section.
static void evt_remove_at(uint8_t i)
{
    if (i >= g_evt_count) { return; }
    evt_release_hw(g_evt_queue[i]);
    for (uint8_t k = i; k + 1U < g_evt_count; ++k) {
        g_evt_queue[k] = g_evt_queue[k + 1U];
    }
    --g_evt_count;
}

// Drop one high=1 (ON/DWELL) event to make room for a de-assert (OFF/SPARK).
// Prefer same channel; else any assert. Returns 1 if a slot was freed.
static uint8_t evt_drop_one_assert(uint8_t prefer_channel)
{
    int8_t drop = -1;
    for (uint8_t i = 0U; i < g_evt_count; ++i) {
        if (g_evt_queue[i].high == 0U) { continue; }
        if (g_evt_queue[i].channel == prefer_channel) {
            drop = (int8_t)i;
            break;
        }
        if (drop < 0) { drop = (int8_t)i; }
    }
    if (drop < 0) { return 0U; }
    evt_remove_at(static_cast<uint8_t>(drop));
    return 1U;
}

static void rearm_head(void);

// Sorted insert by key; returns the position, or 0xFF if dropped.
// Overflow policy: never silently drop OFF/SPARK — drop an ON/DWELL first so
// an open injector/coil can still be closed. Drop new ON/DWELL if still full.
static uint8_t evt_insert_sorted(uint32_t key, uint32_t ts, uint8_t channel,
                                 uint8_t high, uint8_t phase) {
    if (g_evt_count >= EVT_QUEUE_SIZE) {
        ++g_dbg_evt_overflow;
        if (high == 0U) {
            if (evt_drop_one_assert(channel) == 0U) { return 0xFFU; }
        } else {
            return 0xFFU;  // prefer keeping de-asserts already queued
        }
    }
    // Find insertion point (linear search, queue is small)
    uint8_t pos = g_evt_count;
    for (uint8_t i = 0; i < g_evt_count; ++i) {
        if ((int32_t)(key - g_evt_queue[i].key) < 0) {
            pos = i;
            break;
        }
    }
    // Shift right
    for (uint8_t i = g_evt_count; i > pos; --i) {
        g_evt_queue[i] = g_evt_queue[i - 1U];
    }
    g_evt_queue[pos].key = key;
    g_evt_queue[pos].timestamp = ts;
    g_evt_queue[pos].channel = channel;
    g_evt_queue[pos].high = high;
    g_evt_queue[pos].valid = 1U;
    g_evt_queue[pos].phase = phase;
    ++g_evt_count;
    return pos;
}

// Insert an output edge at TIM5 tick `ts`. Called from tooth ISR.
static void evt_insert(uint32_t ts, uint8_t channel, uint8_t high) {
    const bool hw = ems::hal::out_oc_on(channel);
    const uint8_t pos = hw
        ? evt_insert_sorted(ts - kOcPrearmTicks, ts, channel, high, kEvtPrearm)
        : evt_insert_sorted(ts, ts, channel, high, kEvtNormal);
    if (pos == 0xFFU) { return; }
    ++g_dbg_evt_inserted;
    if (pos == 0U) { rearm_head(); }
}

static inline void evt_pop_head(void) {
    --g_evt_count;
    for (uint8_t i = 0; i < g_evt_count; ++i) {
        g_evt_queue[i] = g_evt_queue[i + 1U];
    }
}

// PREARM: hand the edge to the channel's compare when it is free and the edge
// is inside the lead window, then queue the COMMIT at the edge itself.
static void evt_prearm_head(void) {
    const SchedEvent e = g_evt_queue[0];
    evt_pop_head();
    const uint8_t ch = e.channel;
    uint8_t phase = kEvtCommit;
    if (ems::hal::out_oc_on(ch) && g_oc_busy[ch] == 0U) {
        ems::hal::CriticalSectionGuard guard;  // lead check + compare write back to back
        const int32_t lead = (int32_t)(e.timestamp - TIM5_CNT);
        const bool fits = ems::hal::out_oc_is_32bit(ch) || lead < kOcMax16LeadTicks;
        if (lead >= kOcMinLeadTicks && fits) {
            ems::hal::out_oc_arm(ch, e.high, e.timestamp);
            g_oc_busy[ch] = 1U;
            g_oc_ts[ch] = e.timestamp;
            ++g_oc_armed[ch];
            phase = kEvtCommitHw;
        }
    }
    if (phase == kEvtCommit && ch < 8U) { ++g_oc_skip[ch]; }
    // Same slot just freed by the pop: cannot overflow.
    (void)evt_insert_sorted(e.timestamp, e.timestamp, ch, e.high, phase);
}

// Fire queue head: BSRR + optional ts_ring + pin metrics + dequeue.
// capture_ts: path-1 (due) only — path-2 (already late) keeps prior work set (no ts_ring).
static inline void evt_execute_head(uint32_t now, uint8_t capture_ts) {
    if (g_evt_queue[0].phase == kEvtPrearm) {
        evt_prearm_head();
        return;
    }
    const SchedEvent e = g_evt_queue[0];
    uint32_t edge_ts = now;
    if (e.phase == kEvtCommitHw && evt_is_hw_armed(e)) {
#if !defined(EMS_HOST_TEST)
        // rearm_head runs heads ≤16 ticks early inline: never force (or sample the
        // pin) before the compare tick. Bounded wait ≤ ~0.3 µs.
        while ((int32_t)(TIM5_CNT - e.timestamp) < 2) {}
#endif
        if (ems::hal::out_oc_pin_level(e.channel) == e.high) {
            edge_ts = e.timestamp;   // the pin moved on the compare tick
        } else {
            ++g_oc_miss[e.channel];  // COMMIT below lands it at software timing
        }
    }
    gpio_set_pin(e.channel, e.high);
    if (capture_ts != 0U && (e.channel == ECU_CH_INJ1 || e.channel == ECU_CH_IGN1)) {
        const uint8_t ri = g_ts_ring_idx;
        g_ts_ring[ri].ts = edge_ts;
        g_ts_ring[ri].high = e.high;
        g_ts_ring[ri].channel = e.channel;
        g_ts_ring_idx = (ri + 1U) & (TS_RING_SIZE - 1U);
    }
    const uint8_t idx = channel_pin_idx(e.channel);
    if (idx != 0xFFU) {
        pin_transition(idx, e.high);
    }
    ++g_dbg_evt_dispatched;
    evt_pop_head();
}

// Load CCR3 with the queue head — the ONLY place CCR3/CC3IF are written.
// Caller is the TIM5 ISR or holds a critical section. A head that is already
// due (or too close to arm reliably) is executed inline: writing a past value
// into CCR3 and clearing CC3IF would mean no compare match until the 32-bit
// counter wraps (~68.7 s) — the whole schedule would freeze.
static void rearm_head(void) {
    while (g_evt_count > 0U) {
        const uint32_t next_ts = g_evt_queue[0].key;
        if ((int32_t)(next_ts - TIM5_CNT) > 16) {  // >16 ticks (~0.25µs) in future
            TIM5_CCR3 = next_ts;
            TIM5_SR  = ~TIM_SR_CC3IF;  // rc_w0: só CC3IF é limpo
            TIM5_DIER |= TIM_DIER_CC3IE;
            g_evt_armed = 1U;
            // Releitura DEPOIS de escrever CCR3 e limpar CC3IF. A margem de 16 ticks vale ~64 ciclos de CPU,
            // e com fetch frio da Flash a escrita pode demorar mais que isso: se o CNT já alcançou o CCR3, o
            // match foi perdido (CNT passou antes da escrita) ou o flag foi apagado pela limpeza acima (match
            // entre a escrita e a limpeza), e o evento ficaria parado até o wrap de ~68,7 s. Nesse caso o
            // evento é executado aqui. Um CC3IF eventualmente pendente só gera um despacho vazio (inofensivo).
            if ((int32_t)(next_ts - TIM5_CNT) > 0) { return; }
            if (g_evt_queue[0].phase != kEvtPrearm) { ++g_late_event_count; }
            evt_execute_head(TIM5_CNT, 0U);
            continue;
        }
        // A PREARM inside its lead window is on time — only the edge can be late.
        if (g_evt_queue[0].phase != kEvtPrearm) { ++g_late_event_count; }
        evt_execute_head(TIM5_CNT, 0U);
    }
    TIM5_DIER &= ~TIM_DIER_CC3IE;
    g_evt_armed = 0U;
}

// Called from TIM5 ISR when CC3IF fires
void ecu_sched_evt_dispatch(void) {
    const uint32_t now = TIM5_CNT;
    // Process all events that are due (handles simultaneous events)
    while (g_evt_count > 0U) {
        const SchedEvent& e = g_evt_queue[0];
        if ((int32_t)(e.key - now) > 0) { break; }  // still in future
        evt_execute_head(now, 1U);
    }
    rearm_head();
}


// Pin transition verification: count every actual pin state change
volatile uint32_t g_pin_high_count[8];  // [0-3]=INJ CH1-4, [4-7]=IGN CH1-4
volatile uint32_t g_pin_low_count[8];
volatile uint32_t g_pin_seq_error[8];   // consecutive same-direction transitions
// volatile: lido/escrito pela ISR do TIM5 (despacho) e pelo main (prime, pulsos de teste).
static volatile uint8_t g_pin_last_state[8];  // 0=LOW, 1=HIGH, 0xFF=unknown

static inline void pin_transition(uint8_t idx, uint8_t high, uint8_t is_safe_state) {
    if (idx >= 8U) { return; }
    if (g_pin_last_state[idx] == high && high != 0xFFU) {
        if (is_safe_state == 0U) { ++g_pin_seq_error[idx]; }
        return;  // redundant transition — don't double-count
    }
    if (high) {
        ++g_pin_high_count[idx];
        if (idx < 4U) {
            // Injector open watchdog — pin HIGH arms the timer.
            g_inj_open_tick[idx] = TIM5_CNT | 1U;
            if (g_inj_wdog_ticks[idx] == 0U) {
                g_inj_wdog_ticks[idx] = kInjOpenWdogHardTicks;  // force/prime path
            }
        } else if (idx >= ECU_IGN_CH_FIRST && idx < (ECU_IGN_CH_FIRST + 4U)) {
            // Dwell watchdog starts when the coil pin actually goes HIGH — not when
            // DWELL is merely queued (sub-tooth lead can be several ms).
            const uint8_t ign_idx = (uint8_t)(idx - ECU_IGN_CH_FIRST);
            // OR 1: arm tick 0 is the inactive sentinel (TIM5_CNT can be 0).
            g_dwell_arm_tick[ign_idx] = TIM5_CNT | 1U;
            if (g_dwell_wdog_ticks[ign_idx] == 0U) {
                g_dwell_wdog_ticks[ign_idx] = (si::g_dwell_ticks * 7U) / 5U;
            }
        }
    } else {
        ++g_pin_low_count[idx];
        if (idx < 4U) {
            g_inj_open_tick[idx] = 0U;
            g_inj_wdog_ticks[idx] = 0U;
        } else if (idx >= ECU_IGN_CH_FIRST && idx < (ECU_IGN_CH_FIRST + 4U)) {
            // IGN pin LOW = spark/safe: release dwell watchdog for that coil.
            // P3: limpa também o timeout (simetria com o injetor) — um futuro force-HIGH
            // sem arm não herda um watchdog obsoleto.
            g_dwell_arm_tick[idx - ECU_IGN_CH_FIRST] = 0U;
            g_dwell_wdog_ticks[idx - ECU_IGN_CH_FIRST] = 0U;
        }
    }
    g_pin_last_state[idx] = high;
}

static void force_output(uint8_t ch, uint8_t action, uint8_t is_safe_state = 0U, uint8_t bypass_inhibit = 0U);

// Drop pending events for channels matching bit mask (inj or ign cylinder map).
// Also drive matching pins to safe (INJ_OFF / SPARK) and clear dwell arm.
static void purge_events_for_cyl_mask(uint8_t mask, uint8_t is_ign)
{
    if (mask == 0U) { return; }
    uint8_t w = 0U;
    for (uint8_t r = 0U; r < g_evt_count; ++r) {
        const uint8_t ch = g_evt_queue[r].channel;
        const uint8_t bit = (ch < 8U)
            ? (is_ign != 0U ? k_ign_ch_to_bit[ch] : k_inj_ch_to_bit[ch])
            : 0U;
        if (bit != 0U && (mask & bit) != 0U) {
            evt_release_hw(g_evt_queue[r]);  // safe path: forced LOW just below anyway
            continue;  // drop
        }
        if (w != r) { g_evt_queue[w] = g_evt_queue[r]; }
        ++w;
    }
    g_evt_count = w;
    for (uint8_t cyl = 0U; cyl < 4U; ++cyl) {
        if ((mask & (1U << cyl)) == 0U) { continue; }
        if (is_ign != 0U) {
            force_output(si::kIgnCh[cyl], ECU_ACT_SPARK, 1U);
            g_dwell_arm_tick[cyl] = 0U;
        } else {
            force_output(si::kInjCh[cyl], ECU_ACT_INJ_OFF, 1U);
        }
    }
    rearm_head();
}

// Inibição de ignição para as bobinas em `mask`: nenhum DWELL novo, mas a bobina que JÁ está
// carregando termina o dwell e dispara no instante programado. Forçar LOW no meio do dwell
// libera a energia na hora (faísca em ângulo arbitrário, possível pré-ignição/knock); aqui a
// faísca "pulada" sai no ângulo certo e o corte vale a partir do próximo ciclo.
// Bobina carregando (pino HIGH): NÃO é forçada a LOW. Mantém o 1º SPARK já na fila (fila
// ordenada → o mais cedo) e descarta o resto do canal. O SPARK só entra na fila ~1 dente antes
// de disparar (kArmLeadX10), então durante a maior parte do dwell ele ainda não existe: nesse
// caso a bobina é mantida do mesmo jeito e o SPARK da tabela angular, que arm_channel NÃO
// bloqueia pela máscara, o arma depois; o watchdog de dwell (1,4×) é a retaguarda se ele nunca
// vier. Bobina em LOW: descarta tudo e força LOW como antes. Devolve as bobinas mantidas.
static uint8_t purge_ign_keep_active_spark(uint8_t mask)
{
    if (mask == 0U) { return 0U; }
    uint8_t keep_cyl = 0U;   // bobinas carregando
    for (uint8_t cyl = 0U; cyl < 4U; ++cyl) {
        if ((mask & (1U << cyl)) == 0U) { continue; }
        // Com output compare, o hardware pode ter subido o pino antes do COMMIT marcar o arm.
        const uint8_t ch = si::kIgnCh[cyl];
        const bool pin_high = ems::hal::out_oc_on(ch) && ems::hal::out_oc_pin_level(ch) != 0U;
        if (g_dwell_arm_tick[cyl] != 0U || pin_high) {
            keep_cyl = static_cast<uint8_t>(keep_cyl | (1U << cyl));
        }
    }
    // SPARK mantido por bobina carregando: o armado no comparador, se houver; senão o de menor
    // timestamp (a fila é ordenada por key — PREARM fica 100 µs antes —, não pelo instante da borda).
    uint8_t keep_slot[4] = {0xFFU, 0xFFU, 0xFFU, 0xFFU};
    for (uint8_t r = 0U; r < g_evt_count; ++r) {
        const SchedEvent& e = g_evt_queue[r];
        const uint8_t bit = (e.channel < 8U) ? k_ign_ch_to_bit[e.channel] : 0U;
        if (bit == 0U || (keep_cyl & bit) == 0U || e.high != 0U) { continue; }
        uint8_t cyl = 0U;
        while (cyl < 3U && (1U << cyl) != bit) { ++cyl; }
        const uint8_t cur = keep_slot[cyl];
        if (cur == 0xFFU || evt_is_hw_armed(e) ||
            (!evt_is_hw_armed(g_evt_queue[cur]) &&
             (int32_t)(e.timestamp - g_evt_queue[cur].timestamp) < 0)) {
            keep_slot[cyl] = r;
        }
    }
    uint8_t w = 0U;
    for (uint8_t r = 0U; r < g_evt_count; ++r) {
        const uint8_t ch = g_evt_queue[r].channel;
        const uint8_t bit = (ch < 8U) ? k_ign_ch_to_bit[ch] : 0U;
        if (bit != 0U && (mask & bit) != 0U) {
            uint8_t cyl = 0U;
            while (cyl < 3U && (1U << cyl) != bit) { ++cyl; }
            if (keep_slot[cyl] != r) {
                // Bobina carregando: só sai um evento não armado (o armado é o keep_slot), então
                // o pino não é tocado. Bobina parada: forçada LOW logo abaixo.
                evt_release_hw(g_evt_queue[r]);
                continue;  // drop
            }
        }
        if (w != r) { g_evt_queue[w] = g_evt_queue[r]; }
        ++w;
    }
    g_evt_count = w;
    for (uint8_t cyl = 0U; cyl < 4U; ++cyl) {
        if ((mask & (1U << cyl)) == 0U || (keep_cyl & (1U << cyl)) != 0U) { continue; }
        force_output(si::kIgnCh[cyl], ECU_ACT_SPARK, 1U);
        g_dwell_arm_tick[cyl] = 0U;
    }
    rearm_head();
    return keep_cyl;
}

static inline uint32_t scheduler_counter(void)
{
    return TIM5_CNT;  // 32-bit, 62.5 MHz — sem wrap de 16-bit
}

static void sanitize_runtime_calibration(void)
{
    uint8_t clamped = 0U;
    if (si::g_advance_x10 > 600) { si::g_advance_x10 = 600; clamped = 1U; }
    if (si::g_advance_x10 < -200) { si::g_advance_x10 = -200; clamped = 1U; }
    // Dwell ≤ 10 ms (625000 ticks de 16 ns).
    if (si::g_dwell_ticks > 625000U) { si::g_dwell_ticks = 625000U; clamped = 1U; }
    // 100 ms absolute (same as fuel_calc); per-cycle duty is clamped at arm time.
    if (si::g_inj_pw_ticks > 6250000U) { si::g_inj_pw_ticks = 6250000U; clamped = 1U; }
    if (si::g_inj_pw_alt_ticks > 6250000U) { si::g_inj_pw_alt_ticks = 6250000U; clamped = 1U; }
    // EOI lead ∈ [0, 719]: 0–129 = fim na compressão (closed-valve, soak longo);
    // 130–359 = válvula aberta / admissão (estilo Speeduino, default 355);
    // 360–719 = fim no escape/pré-IVO (closed-valve OEM, soak curto na válvula
    // quente — candidato a eoi_idle). Presync mapeia via % 360.
    if (si::g_eoi_lead_deg >= ECU_CYCLE_DEG) { si::g_eoi_lead_deg = ECU_CYCLE_DEG - 1U; clamped = 1U; }
    if (si::g_presync_inj_mode > ECU_PRESYNC_INJ_SEMI_SEQUENTIAL) { si::g_presync_inj_mode = ECU_PRESYNC_INJ_SIMULTANEOUS; clamped = 1U; }
    if (g_presync_ign_mode > ECU_PRESYNC_IGN_WASTED_SPARK) { g_presync_ign_mode = ECU_PRESYNC_IGN_WASTED_SPARK; clamped = 1U; }
    if (clamped != 0U) { ++g_calibration_clamp_count; }
}

static void force_output(uint8_t ch, uint8_t action, uint8_t is_safe_state, uint8_t bypass_inhibit)
{
    // Safe-state transitions (INJ_OFF / SPARK) always allowed — never block a cut.
    // Non-safe ON paths honor inhibit masks so prime cannot bypass fuel-protect,
    // half lockout, rev-limit, or flood-driven mask=0x0F. Explicit bench
    // test-pulse commands (bypass_inhibit=1) are exempt — a fault-latched
    // inhibit mask must not make an operator's FIRE_INJ/FIRE_IGN silently no-op.
    if (is_safe_state == 0U && bypass_inhibit == 0U) {
        const uint8_t is_inj = (ch < ECU_IGN_CH_FIRST) ? 1U : 0U;
        if (is_inj != 0U && action == ECU_ACT_INJ_ON) {
            const uint8_t cyl_bit = (ch < 8U) ? k_inj_ch_to_bit[ch] : 0U;
            if (cyl_bit != 0U && (g_inj_inhibit_mask & cyl_bit) != 0U) { return; }
        }
        if (is_inj == 0U && action == ECU_ACT_DWELL_START) {
            const uint8_t cyl_bit = (ch < 8U) ? k_ign_ch_to_bit[ch] : 0U;
            if (cyl_bit != 0U && (g_ign_inhibit_mask & cyl_bit) != 0U) { return; }
        }
    }
    const uint8_t high = ((action == ECU_ACT_INJ_ON) || (action == ECU_ACT_DWELL_START)) ? 1U : 0U;
    const uint8_t idx = channel_pin_idx(ch);
    if (idx != 0xFFU) {
        gpio_set_pin(ch, high);
        pin_transition(idx, high, is_safe_state);
    }
}

// Returns false when the event was not queued (unknown pin / inhibited).
static bool arm_channel(uint8_t ch, uint32_t target_cnv, uint8_t action)
{
    // Atomic: read TIM5_CNT + queue insert must not interleave with TIM5 dispatch ISR.
    ems::hal::CriticalSectionGuard guard;

    const uint8_t is_inj = (ch < ECU_IGN_CH_FIRST) ? 1U : 0U;
    const uint8_t pin_idx = channel_pin_idx(ch);
    const uint32_t now = scheduler_counter();  // TIM5_CNT, 32-bit

    if (pin_idx == 0xFFU) { ++g_cycle_schedule_drop_count; return false; }

    // Inhibit masks: skip INJ_ON / DWELL_START for masked cylinders.
    if (is_inj != 0U && action == ECU_ACT_INJ_ON) {
        const uint8_t cyl_bit = (ch < 8U) ? k_inj_ch_to_bit[ch] : 0U;
        if (cyl_bit != 0U && (g_inj_inhibit_mask & cyl_bit) != 0U) { return false; }
    }
    if (is_inj == 0U && action == ECU_ACT_DWELL_START) {
        const uint8_t cyl_bit = (ch < 8U) ? k_ign_ch_to_bit[ch] : 0U;
        if (cyl_bit != 0U && (g_ign_inhibit_mask & cyl_bit) != 0U) { return false; }
    }

    const uint8_t high = ((action == ECU_ACT_INJ_ON) || (action == ECU_ACT_DWELL_START)) ? 1U : 0U;
    if (ch == ECU_CH_INJ1) { ++g_dbg_inj1_arm; }
    if (ch == ECU_CH_IGN1) { ++g_dbg_ign1_arm; }

    // Program watchdog timeouts at queue time; pin_transition starts the clock
    // only when the pin actually goes HIGH.
    if (is_inj != 0U && action == ECU_ACT_INJ_ON) {
        uint32_t t = (si::inj_pw_ticks_now() * 6U) / 5U;  // 1.2 × PW
        if (t < ECU_SCHED_US_TO_TICKS(2000U)) { t = ECU_SCHED_US_TO_TICKS(2000U); }
        g_inj_wdog_ticks[pin_idx] = t;
    }
    if (is_inj == 0U && action == ECU_ACT_DWELL_START) {
        const uint8_t ign_idx = (uint8_t)(pin_idx - ECU_IGN_CH_FIRST);
        g_dwell_wdog_ticks[ign_idx] = (si::g_dwell_ticks * 7U) / 5U;
    }

    // Knock window on the primary dwell only. Extra DWELL_STARTs from
    // multi-spark are the same combustion — reopening would call
    // knock_cycle_complete() early and reset knock_count. Gate is a
    // runtime `if` so both PRESENT states stay compiled.
    // SPK-5: sem janela de knock em crank — combustão errática de arranque + ruído
    // mecânico contavam como knock → até 10° de retard live durante a partida.
    if (is_inj == 0U && action == ECU_ACT_DWELL_START &&
        EMS_KNOCK_HW_PRESENT && si::g_knock_sequential != 0U &&
        !ems::engine::is_cranking()) {
        const uint8_t knock_cyl = static_cast<uint8_t>(7U - ch);
        if (!ems::engine::knock_window_open_for(knock_cyl)) {
            ems::engine::knock_window_cycle_end();
            ems::engine::knock_window_open(knock_cyl);
        }
    }
    (void)now;

    // Absolute-timestamp insert (TIM5 domain). Signed lead is wrap-safe on
    // 32-bit TIM5; unsigned `target > tnow` misclassifies near-wrap futures.
    // Min-lead: if target already past / too soon, schedule at tnow+MIN_LEAD.
    // Do NOT count min-lead as STATUS_SCHED_LATE (tooth-ISR latency flood).
    {
        const uint32_t tnow = TIM5_CNT;
        const int32_t lead = (int32_t)(target_cnv - tnow);
        if (lead < (int32_t)STM32_MIN_COMPARE_LEAD_TICKS) {
            evt_insert(tnow + STM32_MIN_COMPARE_LEAD_TICKS, ch, high);
        } else {
            evt_insert(target_cnv, ch, high);
        }
        return true;
    }
}

// Teeth stop arming events (sync lost / table switched): drop queued
// assertions and end every output that is already ON after its commanded
// duration — the coil fires near its intended angle instead of on the
// watchdog at a random one, and the injector delivers its pulse. De-asserts
// already queued are kept (they are on time).
static void forget_armed_targets(void);

static void end_active_outputs_on_time(void)
{
    ems::hal::CriticalSectionGuard guard;
    forget_armed_targets();   // the next table re-arms what was dropped here
    uint8_t w = 0U;
    for (uint8_t r = 0U; r < g_evt_count; ++r) {
        // Asserts saem (o armado no comparador: registra se já subiu, senão volta LOW);
        // de-asserts ficam, inclusive o armado, que dispara no tick certo.
        if (g_evt_queue[r].high != 0U) { evt_release_hw(g_evt_queue[r]); continue; }
        if (w != r) { g_evt_queue[w] = g_evt_queue[r]; }
        ++w;
    }
    g_evt_count = w;
    auto deassert_queued = [](uint8_t ch) {
        for (uint8_t i = 0U; i < g_evt_count; ++i) {
            if (g_evt_queue[i].channel == ch) { return true; }
        }
        return false;
    };
    for (uint8_t cyl = 0U; cyl < 4U; ++cyl) {
        const uint32_t dwell_on = g_dwell_arm_tick[cyl];
        if (dwell_on != 0U && !deassert_queued(si::kIgnCh[cyl])) {
            // SYNC-5: usa o dwell do armamento, não o corrente (um commit de 2 ms entre a
            // abertura e a perda mudava g_dwell_ticks → faísca de conclusão deslocada).
            const uint32_t dur = (g_dwell_arm_dur[cyl] != 0U) ? g_dwell_arm_dur[cyl] : si::g_dwell_ticks;
            arm_channel(si::kIgnCh[cyl], dwell_on + dur, ECU_ACT_SPARK);
        }
        const uint32_t inj_on = g_inj_open_tick[cyl];
        if (inj_on != 0U && !deassert_queued(si::kInjCh[cyl])) {
            // SYNC-5: usa o PW do armamento, não o corrente (ΔPW num transiente de carga).
            const uint32_t pw = (g_inj_arm_pw[cyl] != 0U) ? g_inj_arm_pw[cyl] : si::inj_pw_ticks_now();
            arm_channel(si::kInjCh[cyl], inj_on + pw, ECU_ACT_INJ_OFF);
        }
    }
    rearm_head();
}

static void clear_all_events_and_drive_safe_outputs(void)
{
    si::clear_angle_table();
    forget_armed_targets();
    // Clear TIM5 event queue (armed compare edges released; all outputs forced LOW below)
    for (uint8_t i = 0U; i < g_evt_count; ++i) { evt_release_hw(g_evt_queue[i]); }
    g_evt_count = 0U;
    g_evt_armed = 0U;
    TIM5_DIER &= ~TIM_DIER_CC3IE;
    for (uint8_t i = 0U; i < ECU_CHANNELS; ++i) { force_output(i, (i < ECU_IGN_CH_FIRST) ? ECU_ACT_INJ_OFF : ECU_ACT_SPARK, 1U); }
    for (uint8_t i = 0U; i < 4U; ++i) {
        g_dwell_arm_tick[i] = 0U;
        g_inj_open_tick[i] = 0U;
        g_inj_wdog_ticks[i] = 0U;
    }
    // Close any open knock window — sync lost means no valid combustion cylinder
    si::g_knock_sequential = 0U;
    ems::engine::knock_window_cycle_end();
}

void ecu_sched_outputs_safe_early(void)
{
    // Move-only: body lives in hal/out_pins (same MODER/BSRR polarity).
    ems::hal::out_pins_hw_init();
}

void ECU_Hardware_Init(void)
{
    ems::drv::ckp_set_cmp_ref_half(ems::engine::cfg::kCmpRefHalf);
    // Idempotent re-assert after late boot steps (USB delay, etc.).
    ecu_sched_outputs_safe_early();
    clear_all_events_and_drive_safe_outputs();
}

// Corpos sem guarda: o chamador já está dentro da seção crítica.
static void commit_calibration_locked(int32_t advance_x10, uint32_t dwell_ticks, uint32_t inj_pw_ticks, uint32_t eoi_lead_deg)
{
    if (g_inj_pw_override != 1U) {   // 0 = normal, 2 = apply once then lock
        si::g_advance_x10 = advance_x10;
        si::g_dwell_ticks = dwell_ticks;
        si::g_inj_pw_ticks = inj_pw_ticks;
        if (g_inj_pw_override == 2U) { g_inj_pw_override = 1U; }
    }
    si::g_eoi_lead_deg = eoi_lead_deg;
    sanitize_runtime_calibration();
}

static void set_inj_pw_pair_locked(uint32_t alt_pw_ticks, uint8_t main_is_sequential)
{
    if (g_inj_pw_override != 0U) {
        si::g_inj_pw_main_seq = 0xFFU;   // trava de bancada: só o pulso travado vale
        return;
    }
    si::g_inj_pw_alt_ticks = alt_pw_ticks;
    si::g_inj_pw_main_seq = (main_is_sequential != 0U) ? 1U : 0U;
    sanitize_runtime_calibration();
}

void ecu_sched_commit_calibration_x10(int32_t advance_x10, uint32_t dwell_ticks, uint32_t inj_pw_ticks, uint32_t eoi_lead_deg)
{
    ems::hal::CriticalSectionGuard guard;
    commit_calibration_locked(advance_x10, dwell_ticks, inj_pw_ticks, eoi_lead_deg);
}

// Par de PW + commit numa só seção crítica: a ISR do TIM5 nunca vê o modo novo
// (main_seq) com o pulso velho (g_inj_pw_ticks), o que daria ½× ou 2× o combustível
// numa troca presync↔sequencial. Ordem igual à das duas chamadas separadas (par, depois commit).
void ecu_sched_commit_calibration_pair_x10(int32_t advance_x10, uint32_t dwell_ticks, uint32_t inj_pw_ticks,
                                           uint32_t eoi_lead_deg, uint32_t alt_pw_ticks, uint8_t main_is_sequential)
{
    ems::hal::CriticalSectionGuard guard;
    set_inj_pw_pair_locked(alt_pw_ticks, main_is_sequential);
    commit_calibration_locked(advance_x10, dwell_ticks, inj_pw_ticks, eoi_lead_deg);
}
void ecu_sched_set_advance_x10(int32_t advance_x10) { ems::hal::CriticalSectionGuard guard; si::g_advance_x10 = advance_x10; sanitize_runtime_calibration(); }
void ecu_sched_set_cyl_retard_x10(const uint16_t retard_x10[4])
{
    ems::hal::CriticalSectionGuard guard;
    for (uint8_t i = 0U; i < 4U; ++i) {
        si::g_cyl_retard_x10[i] = (retard_x10[i] > 300U) ? 300 : static_cast<int16_t>(retard_x10[i]);
    }
}
void ecu_sched_set_dwell_ticks(uint32_t dwell) { ems::hal::CriticalSectionGuard guard; si::g_dwell_ticks = dwell; sanitize_runtime_calibration(); }
void ecu_sched_set_inj_pw_ticks(uint32_t pw_ticks) { ems::hal::CriticalSectionGuard guard; if (g_inj_pw_override == 0U) { si::g_inj_pw_ticks = pw_ticks; } sanitize_runtime_calibration(); }
void ecu_sched_set_inj_pw_pair(uint32_t alt_pw_ticks, uint8_t main_is_sequential)
{
    ems::hal::CriticalSectionGuard guard;
    set_inj_pw_pair_locked(alt_pw_ticks, main_is_sequential);
}

void ecu_sched_gap_diag(uint32_t out[4])
{
    out[0] = g_gap_rebuild_max; out[1] = g_gap_rebuild_last;
    out[2] = g_gap_arm0_max;    out[3] = g_gap_arm0_last;
}

void ecu_sched_gap_diag_reset(void)
{
    g_gap_rebuild_max = 0U;
    g_gap_arm0_max = 0U;
}
void ecu_sched_set_eoi_lead_deg(uint32_t eoi_lead_deg) { ems::hal::CriticalSectionGuard guard; si::g_eoi_lead_deg = eoi_lead_deg; sanitize_runtime_calibration(); }
void ecu_sched_set_presync_enable(uint8_t enable) { ems::hal::CriticalSectionGuard guard; g_presync_enable = (enable != 0U) ? 1U : 0U; }
void ecu_sched_set_presync_inj_auto(uint8_t on) { ems::hal::CriticalSectionGuard guard; g_presync_inj_auto = on ? 1U : 0U; }

void ecu_sched_set_presync_inj_mode(uint8_t mode) { ems::hal::CriticalSectionGuard guard; si::g_presync_inj_mode = mode; sanitize_runtime_calibration(); }
void ecu_sched_set_presync_ign_mode(uint8_t mode) { ems::hal::CriticalSectionGuard guard; g_presync_ign_mode = mode; sanitize_runtime_calibration(); }
void ecu_sched_dwell_watchdog(void)
{
    // A trava de PW de bancada NÃO desliga este watchdog: com ela ligada e sem sync, o SPARK
    // de um pulso de teste perdido deixava a bobina energizada sem retaguarda (o ecu_sched.h
    // promete o watchdog como backstop do teste de bobina).
    for (uint8_t i = 0U; i < 4U; ++i) {
        ems::hal::CriticalSectionGuard guard;
        // `now` dentro da guarda: lido antes, a ISR podia armar depois (arm > now) e a
        // subtração sem sinal virava ~2^32, disparando o watchdog à toa. Signed: arm no
        // futuro dá negativo (não expira).
        const uint32_t now  = TIM5_CNT;
        const uint32_t arm  = g_dwell_arm_tick[i];  // TIM5_CNT at pin HIGH
        const uint32_t tout = g_dwell_wdog_ticks[i];
        if (arm != 0U && tout != 0U &&
            static_cast<int32_t>(now - arm) >= static_cast<int32_t>(tout)) {  // 32-bit wrap-safe
            // Force LOW *and* purge queued re-assert (DWELL still in queue after
            // a premature trip would re-charge the coil with no arm).
            purge_events_for_cyl_mask(static_cast<uint8_t>(1U << i), 1U);
            g_dwell_arm_tick[i] = 0U;
            g_dwell_wdog_ticks[i] = 0U;
            ++g_dwell_watchdog_count;
        }
    }
}

uint32_t ecu_sched_dwell_watchdog_count(void) { return g_dwell_watchdog_count; }

void ecu_sched_inj_watchdog(void)
{
    // Idem ao watchdog de dwell: ativo também com a trava de PW de bancada.
    for (uint8_t i = 0U; i < 4U; ++i) {
        ems::hal::CriticalSectionGuard guard;
        const uint32_t now  = TIM5_CNT;  // dentro da guarda: ver ecu_sched_dwell_watchdog
        const uint32_t open = g_inj_open_tick[i];
        const uint32_t tout = g_inj_wdog_ticks[i];
        if (open != 0U && tout != 0U &&
            static_cast<int32_t>(now - open) >= static_cast<int32_t>(tout)) {
            // Force OFF + purge any pending re-assert for this cylinder.
            purge_events_for_cyl_mask(static_cast<uint8_t>(1U << i), 0U);
            g_inj_open_tick[i] = 0U;
            g_inj_wdog_ticks[i] = 0U;
            ++g_inj_watchdog_count;
        }
    }
}

uint32_t ecu_sched_inj_watchdog_count(void) { return g_inj_watchdog_count; }

// Retaguarda pela verdade do pino (output compare): uma saída em HIGH no IDR sem arm de software
// (g_dwell_arm_tick / g_inj_open_tick) em dois polls seguidos é um COMMIT perdido ou um descarte
// que não soltou o comparador. Força LOW. Um poll só não basta: entre o match de hardware e o
// COMMIT (latência da ISR, µs) o arm ainda é 0.
static void oc_orphan_poll(void)
{
    for (uint8_t ch = 0U; ch < 8U; ++ch) {
        if (!ems::hal::out_oc_on(ch)) { continue; }
        ems::hal::CriticalSectionGuard guard;
        const uint8_t idx = channel_pin_idx(ch);
        const uint32_t arm = (idx < 4U) ? g_inj_open_tick[idx] : g_dwell_arm_tick[idx - ECU_IGN_CH_FIRST];
        if (ems::hal::out_oc_pin_level(ch) == 0U || arm != 0U) { g_oc_orphan_seen[ch] = 0U; continue; }
        if (g_oc_orphan_seen[ch] == 0U) { g_oc_orphan_seen[ch] = 1U; continue; }
        g_oc_orphan_seen[ch] = 0U;
        ++g_oc_orphan[ch];
        force_output(ch, (idx < 4U) ? ECU_ACT_INJ_OFF : ECU_ACT_SPARK, 1U);
    }
}

void ecu_sched_watchdog_poll(void)
{
    ecu_sched_dwell_watchdog();
    ecu_sched_inj_watchdog();
    oc_orphan_poll();
}

void ecu_sched_oc_diag(EcuSchedOcDiag* out)
{
    if (out == nullptr) { return; }
    ems::hal::CriticalSectionGuard guard;
    out->enabled_mask = ems::hal::g_out_oc_enabled_mask;
    for (uint8_t ch = 0U; ch < 8U; ++ch) {
        out->armed[ch] = g_oc_armed[ch];
        out->miss[ch] = g_oc_miss[ch];
        out->skip[ch] = g_oc_skip[ch];
        out->orphan[ch] = g_oc_orphan[ch];
    }
}

void ecu_sched_oc_diag_reset(void)
{
    ems::hal::CriticalSectionGuard guard;
    for (uint8_t ch = 0U; ch < 8U; ++ch) {
        g_oc_armed[ch] = 0U; g_oc_miss[ch] = 0U; g_oc_skip[ch] = 0U; g_oc_orphan[ch] = 0U;
    }
}

#if !defined(EMS_HOST_TEST)
// Sobrescreve o hook fraco do SysTick (hal/stm32h562/system.cpp): 8 comparações por ms, cada
// canal sob CriticalSectionGuard (atômico contra o TIM5). SysTick tem prioridade 11, abaixo do TIM5.
extern "C" void ecu_sched_systick_hook(void) noexcept { ecu_sched_watchdog_poll(); }
#endif

uint8_t ecu_sched_is_sequential(void) { return si::g_knock_sequential; }
uint8_t ecu_sched_presync_inj_mode(void) { return si::g_presync_inj_mode; }
void ecu_sched_reset_diagnostic_counters(void)
{
    ems::hal::CriticalSectionGuard guard;
    g_late_event_count = 0U;
    g_cycle_schedule_drop_count = 0U;
    g_calibration_clamp_count = 0U;
        si::g_pw_duty_clamp_count = 0U;
    g_dwell_watchdog_count = 0U;
    g_inj_watchdog_count = 0U;
}

void ecu_sched_fire_prime_pulse(uint32_t pw_us)
{
    if (pw_us == 0U) { return; }
    if (pw_us > 30000U) { pw_us = 30000U; }
    const uint32_t off_cnv = scheduler_counter() + ECU_SCHED_US_TO_TICKS(pw_us);
    {
        // Contexto main: GPIO + pin_transition (estado/watchdogs compartilhados com a ISR do
        // TIM5) têm de ser atômicos em relação ao despacho INJ_OFF/SPARK.
        ems::hal::CriticalSectionGuard guard;
        for (uint8_t i = 0U; i < 4U; ++i) { force_output(si::kInjCh[i], ECU_ACT_INJ_ON); }
    }
    for (uint8_t i = 0U; i < 4U; ++i) { arm_channel(si::kInjCh[i], off_cnv, ECU_ACT_INJ_OFF); }
    ++g_diag_prime_fired;
}

void ecu_sched_test_pulse_inj(uint8_t cyl, uint32_t pw_us)
{
    if (cyl > 3U || pw_us == 0U) { return; }
    if (pw_us > 30000U) { pw_us = 30000U; }
    const uint8_t ch = si::kInjCh[cyl];
    const uint32_t off_cnv = scheduler_counter() + ECU_SCHED_US_TO_TICKS(pw_us);
    {
        ems::hal::CriticalSectionGuard guard;  // atômico vs. ISR do TIM5 (ver prime)
        force_output(ch, ECU_ACT_INJ_ON, 0U, 1U);
    }
    arm_channel(ch, off_cnv, ECU_ACT_INJ_OFF);
}

void ecu_sched_test_pulse_ign(uint8_t cyl, uint32_t dwell_us)
{
    if (cyl > 3U) { return; }
    if (dwell_us == 0U) { dwell_us = 3000U; }
    if (dwell_us > 10000U) { dwell_us = 10000U; }
    const uint8_t ch = si::kIgnCh[cyl];
    const uint32_t spark_cnv = scheduler_counter() + ECU_SCHED_US_TO_TICKS(dwell_us);
    {
        ems::hal::CriticalSectionGuard guard;  // atômico vs. ISR do TIM5 (ver prime)
        force_output(ch, ECU_ACT_DWELL_START, 0U, 1U);
    }
    // Arm watchdog for this manual dwell (DWELL already forced HIGH; SPARK is
    // only queued). pin_transition(LOW) / watchdog release the arm tick.
    {
        ems::hal::CriticalSectionGuard guard;
        // pin_transition already armed on force HIGH; keep explicit ticks for tests.
        g_dwell_arm_tick[cyl]  = scheduler_counter() | 1U;
        g_dwell_wdog_ticks[cyl] = (ECU_SCHED_US_TO_TICKS(dwell_us) * 7U) / 5U;
    }
    arm_channel(ch, spark_cnv, ECU_ACT_SPARK);
}

void ecu_sched_test_all_outputs_safe(void)
{
    ems::hal::CriticalSectionGuard guard;
    clear_all_events_and_drive_safe_outputs();
}

void ecu_sched_set_mspark(uint8_t count, uint32_t inter_dwell_ticks, uint32_t atdc_limit_deg)
{
    ems::hal::CriticalSectionGuard guard;
    si::g_mspark_count            = (count > 3U) ? 3U : count;
    si::g_mspark_inter_dwell_ticks = inter_dwell_ticks;
    si::g_mspark_atdc_limit_deg   = (atdc_limit_deg == 0U) ? 18U : atdc_limit_deg;
}

void ecu_sched_set_inj_inhibit_mask(uint8_t mask)
{
    ems::hal::CriticalSectionGuard guard;
    const uint8_t new_mask = mask & 0x0FU;
    // Rising bits only: purge+force OFF for newly inhibited cylinders so a
    // mid-pulse fuel cut cannot leave an injector stuck open. Clearing the
    // mask (re-enable) only updates the mask; OFF/ON pairing resumes on next arm.
    const uint8_t newly = static_cast<uint8_t>(new_mask & ~g_inj_inhibit_mask);
    g_inj_inhibit_mask = new_mask;
    if (newly != 0U) {
        purge_events_for_cyl_mask(newly, 0U);
    }
}
uint8_t ecu_sched_get_inj_inhibit_mask(void) { return g_inj_inhibit_mask; }

void ecu_sched_set_ign_inhibit_mask(uint8_t mask)
{
    ems::hal::CriticalSectionGuard guard;
    const uint8_t new_mask = mask & 0x0FU;
    const uint8_t newly = static_cast<uint8_t>(new_mask & ~g_ign_inhibit_mask);
    g_ign_inhibit_mask = new_mask;
    // Spark-cut (limp rev_cut / spark-skip): no pending dwell survives for inhibited coils, but a
    // coil already charging finishes its dwell and fires on time (see purge_ign_keep_active_spark).
    // Rev-limit production is fuel-only and leaves mask=0.
    if (newly != 0U) {
        const uint8_t charging = purge_ign_keep_active_spark(newly);
        // A bobina que ainda vai disparar é uma combustão válida: mantém a janela de knock dela.
        ems::engine::knock_window_cycle_end_if_cyl_mask(
            static_cast<uint8_t>(newly & ~charging));
    }
}
uint8_t ecu_sched_get_ign_inhibit_mask(void) { return g_ign_inhibit_mask; }

// Bench / protocol: lock PW for one commit then ignore main-loop PW writes (was raw g_inj_pw_override poke).
void ecu_sched_bench_pw_lock_next_commit(void)
{
    ems::hal::CriticalSectionGuard guard;
    g_inj_pw_override = 2U;  // write-once then lock
    si::g_inj_pw_main_seq = 0xFFU;
}

uint8_t ecu_sched_bench_pw_override_state(void)
{
    return g_inj_pw_override;
}

void ecu_sched_bench_pw_lock_clear(void)
{
    ems::hal::CriticalSectionGuard guard;
    g_inj_pw_override = 0U;
}

void ecu_sched_get_angle_trace(uint32_t *gap_ts,
                               uint8_t *ring_idx,
                               EcuSchedTsSample out_last8[8])
{
    // Snapshot without CS: single-reader protocol path; worst case is a torn
    // sample on concurrent ISR update — acceptable for angle diagnostics.
    if (gap_ts != nullptr) { *gap_ts = g_last_gap_ts; }
    const uint8_t ridx = g_ts_ring_idx;
    if (ring_idx != nullptr) { *ring_idx = ridx; }
    if (out_last8 == nullptr) { return; }
    for (uint8_t i = 0U; i < 8U; ++i) {
        const uint8_t ri = static_cast<uint8_t>((ridx + TS_RING_SIZE - 8U + i) & (TS_RING_SIZE - 1U));
        out_last8[i].ts = g_ts_ring[ri].ts;
        out_last8[i].high = g_ts_ring[ri].high;
        out_last8[i].channel = g_ts_ring[ri].channel;
    }
}

void ecu_sched_get_pin_counts_u32x24(uint32_t out[24])
{
    if (out == nullptr) { return; }
    for (uint8_t i = 0U; i < 8U; ++i) {
        out[i * 3U + 0U] = g_pin_high_count[i];
        out[i * 3U + 1U] = g_pin_low_count[i];
        out[i * 3U + 2U] = g_pin_seq_error[i];
    }
}

void ecu_sched_get_diag_snapshot(EcuSchedDiagSnapshot *out)
{
    if (out == nullptr) { return; }
    out->late_event_count = g_late_event_count;
    out->cycle_schedule_drop_count = g_cycle_schedule_drop_count;
    out->inj1_arm = g_dbg_inj1_arm;
    out->seq_calls = g_dbg_seq_calls;
    out->evt_overflow = g_dbg_evt_overflow;
    out->clear_all_count = g_dbg_clear_all_count;
    out->presync_count = g_dbg_presync_count;
    out->dwell_watchdog_count = g_dwell_watchdog_count;
    out->phase_skip = g_dbg_phase_skip;
    out->phase_fire = g_dbg_phase_fire;
    out->evt_inserted = g_dbg_evt_inserted;
    out->evt_dispatched = g_dbg_evt_dispatched;
    out->diag_presync_revs = g_diag_presync_revs;
    out->diag_seq_revs = g_diag_seq_revs;
    out->diag_clear_all_count = g_diag_clear_all_count;
}

static uint8_t inj_ch_cyl(uint8_t ch)
{
    for (uint8_t cyl = 0U; cyl < 4U; ++cyl) {
        if (si::kInjCh[cyl] == ch) { return cyl; }
    }
    return 0U;
}

// Last armed target time per channel and action (DWELL/SPARK/INJ_ON),
// 0 = none. A table rebuilt at a gap may re-list an event whose arming tooth
// moved across the rebuild point; it must fire once per cycle, never twice.
static uint32_t s_last_target[8][3];

static void forget_armed_targets(void)
{
    for (auto& row : s_last_target) { for (uint32_t& v : row) { v = 0U; } }
}

// Turn one angle-table event (its angle already converted to TIM5 time `t`)
// into queued output edges. Durations are applied in time here.
static void arm_angle_event(uint8_t ch, uint8_t action, uint32_t t, uint32_t tooth_ticks)
{
    if (ch < 8U && action <= ECU_ACT_SPARK && action != ECU_ACT_INJ_OFF) {
        const uint8_t k = (action == ECU_ACT_INJ_ON) ? 0U : (uint8_t)(action - 1U);
        // Same event once per cycle: 720° sequential, 360° presync. Half of
        // that separates a duplicate from the next cycle's event.
        const uint32_t half_cycle = tooth_ticks * ((si::g_knock_sequential != 0U) ? 60U : 30U);
        const uint32_t last = s_last_target[ch][k];
        const int32_t d = (int32_t)(t - last);
        if (last != 0U && d > -(int32_t)half_cycle && d < (int32_t)half_cycle) { return; }
        s_last_target[ch][k] = t | 1U;
    }
    switch (action) {
    case ECU_ACT_DWELL_START: {   // t = this coil's spark time
        // Less than half the dwell left (first table after sync / mode change).
        const int32_t remain = (int32_t)(t - TIM5_CNT);
        const uint8_t dw_cyl = (uint8_t)(channel_pin_idx(ch) - ECU_IGN_CH_FIRST);
        if (remain < (int32_t)(si::g_dwell_ticks / 2U)) {
            // SYNC-1: antes descartava a carga (break) mas a entrada SPARK continuava a
            // ser armada (faísca sem energia) e o INJ_ON era independente → misfire de 1
            // ciclo com combustível cru no escape (sobreaquece o catalisador em re-syncs
            // repetidos). Agora arma dwell PARCIAL a partir de agora quando ainda há tempo
            // útil: a bobina carrega o que der e a faísca tem energia — o combustível nunca
            // fica órfão. Só descarta se o spark já passou (sem tempo de carga nenhum).
            if (remain > (int32_t)ECU_SCHED_US_TO_TICKS(300U)) {
                arm_channel(ch, TIM5_CNT, ECU_ACT_DWELL_START);
                if (dw_cyl < 4U) { g_dwell_arm_dur[dw_cyl] = (uint32_t)remain; }  // SYNC-5
            }
            break;
        }
        arm_channel(ch, t - si::g_dwell_ticks, ECU_ACT_DWELL_START);
        if (dw_cyl < 4U) { g_dwell_arm_dur[dw_cyl] = si::g_dwell_ticks; }  // SYNC-5
        break;
    }
    case ECU_ACT_SPARK: {
        arm_channel(ch, t, ECU_ACT_SPARK);
        // Multi-spark (MS42): re-charge 1° after each spark for the
        // inter-dwell time, while the last spark stays before ATDC limit.
        const uint8_t n_extra = si::g_mspark_count;
        if (n_extra == 0U || tooth_ticks == 0U) { break; }
        const uint32_t rest = tooth_ticks / 6U;                       // 1°
        const uint32_t step = rest + si::g_mspark_inter_dwell_ticks;
        const int32_t window_x10 = si::g_advance_x10 + (int32_t)si::g_mspark_atdc_limit_deg * 10;
        for (uint8_t n = 1U; n <= n_extra; ++n) {
            // Y1: arredonda PARA CIMA a conversão ticks→graus. A divisão truncada fazia
            // span_x10 ligeiramente menor → admitia um spark extra que na verdade já
            // ultrapassava o limite ATDC. Para cima = check conservador (último spark
            // fica antes do limite).
            const uint64_t span_x10 =
                (((uint64_t)step * n * 60U) + tooth_ticks - 1U) / tooth_ticks;
            if ((int64_t)span_x10 >= window_x10) { break; }
            const uint32_t spark_n = t + step * n;
            arm_channel(ch, spark_n - si::g_mspark_inter_dwell_ticks, ECU_ACT_DWELL_START);
            arm_channel(ch, spark_n, ECU_ACT_SPARK);
        }
        break;
    }
    case ECU_ACT_INJ_ON: {
        const int32_t trim = (int32_t)ems::engine::cyl_fuel_trim_pct[inj_ch_cyl(ch)];
        uint32_t pw = (uint32_t)(((uint64_t)si::inj_pw_ticks_now() * (uint32_t)(100 + trim)) / 100U);
        // ≤ 90 % of the time between two openings (one per 720° sequential,
        // one per 360° presync) so a pulse can never merge into the next.
        const uint32_t teeth = (si::g_knock_sequential != 0U) ? 120U : 60U;
        const uint64_t max_pw = ((uint64_t)tooth_ticks * teeth * 9U) / 10U;
        if (tooth_ticks != 0U && pw > max_pw) { pw = (uint32_t)max_pw; ++si::g_pw_duty_clamp_count; }
        if (pw == 0U) { break; }
        if (arm_channel(ch, t, ECU_ACT_INJ_ON)) {
            arm_channel(ch, t + pw, ECU_ACT_INJ_OFF);
            const uint8_t inj_cyl = inj_ch_cyl(ch);
            if (inj_cyl < 4U) { g_inj_arm_pw[inj_cyl] = pw; }  // SYNC-5: PW do armamento
            // Watchdog on the pulse actually queued (trim + duty clamp).
            const uint32_t wd = (uint32_t)(((uint64_t)pw * 6U) / 5U);
            g_inj_wdog_ticks[channel_pin_idx(ch)] =
                (wd < ECU_SCHED_US_TO_TICKS(2000U)) ? ECU_SCHED_US_TO_TICKS(2000U) : wd;
        }
        break;
    }
    default:
        arm_channel(ch, t, action);
        break;
    }
}

void ecu_sched_on_stall(void)
{
    // ckp_stall_poll() põe o decoder em LOSS_OF_SYNC mas, sem dentes, o hook por dente nunca
    // roda: fila de eventos, dwell pendente e janela de knock ficariam abertos até o watchdog.
    ems::hal::CriticalSectionGuard guard;
    // Só limpa tudo: end_active_outputs_on_time() enfileira os SPARK/INJ_OFF "no tempo" e a
    // limpeza logo depois os descartava (a 1ª chamada não tinha efeito). Motor parado, forçar
    // LOW imediato é o certo.
    clear_all_events_and_drive_safe_outputs();
    g_hook_prev_valid = 0U; g_hook_prev_tooth = 0U; g_cmp_phase_seen = 0U;
    ++g_dbg_clear_all_count;
    ++g_diag_clear_all_count;
}

namespace ems::engine {
void ecu_sched_on_tooth_hook(const ems::drv::CkpSnapshot& snap) noexcept
{
    static uint8_t s_unsync_teeth = 0U;
    static uint8_t s_pending_rebuild = 0U;   // SYNC-6: houve perda de sync desde o último rebuild
    if ((snap.state != ems::drv::SyncState::FULL_SYNC) && (snap.state != ems::drv::SyncState::HALF_SYNC)) {
        if (s_unsync_teeth == 0U && g_hook_prev_valid != 0U) { end_active_outputs_on_time(); }
        s_pending_rebuild = 1U;
        if (s_unsync_teeth < 0xFFU) { ++s_unsync_teeth; }
        if (s_unsync_teeth > g_diag_unsync_teeth_peak) { g_diag_unsync_teeth_peak = s_unsync_teeth; }
        if (s_unsync_teeth >= 60U && g_hook_prev_valid != 0U) {
            clear_all_events_and_drive_safe_outputs();
            g_hook_prev_valid = 0U; g_hook_prev_tooth = 0U; g_cmp_phase_seen = 0U;
            ++g_dbg_clear_all_count;
            ++g_diag_clear_all_count;
        }
        return;
    }
    s_unsync_teeth = 0U;

    // Com o motor sincronizado e girando o travamento de PW de bancada acaba: deixado ligado,
    // ele desligava os watchdogs de dwell/injetor e congelava avanço e dwell no último commit.
    if (g_inj_pw_override != 0U) {
        ems::hal::CriticalSectionGuard guard;
        g_inj_pw_override = 0U;
    }

    // Cam-present gate: decoupled from phase_A (which now toggles at every gap).
    // Requires 2 validated CMP edges since last sync loss.
    g_cmp_phase_seen = (snap.cmp_confirms >= 2U) ? 1U : 0U;

    // Auto-select presync injection mode by cranking state
    // SIMULTANEOUS during crank (batch-fire), SEMI_SEQUENTIAL after
    if (g_presync_inj_auto) {
        si::g_presync_inj_mode = ems::engine::is_cranking()
            ? ECU_PRESYNC_INJ_SIMULTANEOUS
            : ECU_PRESYNC_INJ_SEMI_SEQUENTIAL;
    }

    // SYNC-6: força rebuild no primeiro gap após qualquer perda de sync, mesmo se a perda
    // ocorreu logo após o gap (prev_tooth==0) — antes a tabela antiga continuava a armar
    // eventos uma revolução inteira, possivelmente 360° fora de fase após correção CMP.
    const uint8_t gap_now = (snap.tooth_index == 0U) ? 1U : 0U;
    const uint8_t rev_boundary = (gap_now &&
        (((g_hook_prev_valid != 0U) && (g_hook_prev_tooth != 0U)) ||
         (s_pending_rebuild != 0U))) ? 1U : 0U;
    if (rev_boundary != 0U) {
        s_pending_rebuild = 0U;
        g_last_gap_ts = snap.last_tim5_capture;  // TIM5 timestamp of gap (tooth 0)
        const bool use_presync = (snap.state == ems::drv::SyncState::HALF_SYNC && g_presync_enable != 0U && g_cmp_phase_seen == 0U)
                              || (snap.state == ems::drv::SyncState::FULL_SYNC && g_cmp_phase_seen == 0U);
        // Mode change presync↔sequential: drop pending events from the previous
        // table (wrong phase / bank / half-PW) before rebuilding.
        static uint8_t s_prev_sched_mode = 0xFFU;  // 0=presync, 1=seq, 0xFF=none
        const uint8_t mode = use_presync ? 0U : 1U;
        if (s_prev_sched_mode != 0xFFU && s_prev_sched_mode != mode) {
            end_active_outputs_on_time();
        }
        s_prev_sched_mode = mode;
        const uint32_t rebuild_t0 = TIM5_CNT;
        if (use_presync) {
            ++g_dbg_presync_count;
            ++g_diag_presync_revs;
            si::rebuild_presync_revolution(snap);
        } else {
            // Every revolution: latest advance/EOI reach the table within 360°.
            ++g_dbg_seq_calls;
            ++g_diag_seq_revs;
            si::rebuild_sequential_cycle(snap);
        }
        {
            const uint32_t d = TIM5_CNT - rebuild_t0;
            g_gap_rebuild_last = d;
            if (d > g_gap_rebuild_max) { g_gap_rebuild_max = d; }
        }
    }

    const uint8_t tooth_index = (uint8_t)snap.tooth_index;
    const uint32_t tooth_mask = (tooth_index < 32U)
        ? (si::g_angle_tooth_mask_lo & (1UL << tooth_index))
        : (si::g_angle_tooth_mask_hi & (1UL << (tooth_index - 32U)));
    if (tooth_mask != 0U) {
        const uint32_t period_ns = (snap.predicted_tooth_period_ns != 0U)
            ? snap.predicted_tooth_period_ns
            : snap.tooth_period_ns;
        const uint32_t tooth_ticks = TOOTH_NS_TO_SCHED(period_ns);
        // Anchor on the hardware capture of this tooth, not on TIM5_CNT read
        // here: ISR latency and hook work must not shift the angle.
        const uint32_t edge = snap.last_tim5_capture;
        const uint8_t current_phase = snap.phase_A ? ECU_PHASE_A : ECU_PHASE_B;
        const uint32_t arm_t0 = TIM5_CNT;
        for (uint8_t i = 0U; i < si::g_angle_table_count; ++i) {
            const AngleEvent_t *e = &si::g_angle_table[i];
            if (e->tooth_index != tooth_index) { continue; }
            if ((e->phase_A != ECU_PHASE_ANY) && (e->phase_A != current_phase)) { ++g_dbg_phase_skip; continue; }
            ++g_dbg_phase_fire;
            const uint32_t t = edge + (uint32_t)(((uint64_t)e->offset_x256 * tooth_ticks) >> 8U);
            arm_angle_event(e->channel, e->action, t, tooth_ticks);
        }
        if (tooth_index == 0U) {   // só o dente do gap: é onde se acumulam as entradas "now" do rebuild
            const uint32_t d = TIM5_CNT - arm_t0;
            g_gap_arm0_last = d;
            if (d > g_gap_arm0_max) { g_gap_arm0_max = d; }
        }
    }

    g_hook_prev_valid = 1U; g_hook_prev_tooth = snap.tooth_index;
}
}

namespace ems::drv {
void schedule_on_tooth(const CkpSnapshot& snap) noexcept { ems::engine::ecu_sched_on_tooth_hook(snap); }
}

#if defined(EMS_HOST_TEST)
void ecu_sched_test_reset(void)
{
    g_late_event_count = 0U; g_cycle_schedule_drop_count = 0U; g_calibration_clamp_count = 0U;
    g_presync_enable = 1U; g_presync_inj_auto = 0U; si::g_presync_inj_mode = ECU_PRESYNC_INJ_SEMI_SEQUENTIAL; g_presync_ign_mode = ECU_PRESYNC_IGN_WASTED_SPARK;
    g_hook_prev_valid = 0U; g_hook_prev_tooth = 0U;
    forget_armed_targets();
    for (uint8_t i = 0U; i < 4U; ++i) { si::g_cyl_retard_x10[i] = 0; }
    si::g_advance_x10 = 100; si::g_dwell_ticks = 140625U; si::g_inj_pw_ticks = 140625U; si::g_eoi_lead_deg = 355U;
    si::g_angle_table_count = 0U; si::g_angle_tooth_mask_lo = 0U; si::g_angle_tooth_mask_hi = 0U;
    si::g_pw_duty_clamp_count = 0U;
    si::g_inj_pw_alt_ticks = 0U; si::g_inj_pw_main_seq = 0xFFU;
    g_inj_inhibit_mask = 0U;
    g_ign_inhibit_mask = 0U;
    si::g_mspark_count = 0U; si::g_mspark_inter_dwell_ticks = 0U; si::g_mspark_atdc_limit_deg = 18U;
    // Reset dwell / inj open watchdog state
    for (uint8_t i = 0U; i < 4U; ++i) {
        g_dwell_arm_tick[i] = 0U; g_dwell_wdog_ticks[i] = 0U;
        g_inj_open_tick[i] = 0U; g_inj_wdog_ticks[i] = 0U;
    }
    g_dwell_watchdog_count = 0U;
    g_inj_watchdog_count = 0U;
    g_inj_pw_override = 0U;
    // Reset TIM5 event queue
    g_evt_count = 0U; g_evt_armed = 0U;
    for (uint8_t i = 0U; i < EVT_QUEUE_SIZE; ++i) { g_evt_queue[i].valid = 0U; }
    // Output compare: modelo de host desligado (cada teste liga o seu) e estado dos canais limpo.
    ems::hal::out_oc_host::reset();
    for (uint8_t i = 0U; i < 8U; ++i) {
        g_oc_busy[i] = 0U; g_oc_ts[i] = 0U; g_oc_orphan_seen[i] = 0U;
        g_oc_armed[i] = 0U; g_oc_miss[i] = 0U; g_oc_skip[i] = 0U; g_oc_orphan[i] = 0U;
    }
    ems_test_tim5_ccr3 = 0U; ems_test_tim5_sr = 0U; ems_test_tim5_dier = 0U; ems_test_tim5_cnt = 0U;
    // Reset mode/diag counters — testes de transição presync↔sequencial dependem
    // de arrancar em estado limpo (senão herdam contagem de testes anteriores).
    g_diag_presync_revs = 0U; g_diag_seq_revs = 0U;
    si::g_knock_sequential = 0U; g_cmp_phase_seen = 0U;
}
uint8_t ecu_sched_test_angle_table_size(void) { return si::g_angle_table_count; }
uint8_t ecu_sched_test_get_angle_event(uint8_t index, uint8_t *tooth, uint16_t *offset_x256, uint8_t *ch, uint8_t *action, uint8_t *phase)
{
    if (index >= si::g_angle_table_count) { return 0U; }
    *tooth = si::g_angle_table[index].tooth_index; *offset_x256 = si::g_angle_table[index].offset_x256; *ch = si::g_angle_table[index].channel; *action = si::g_angle_table[index].action; *phase = si::g_angle_table[index].phase_A; return 1U;
}
int32_t ecu_sched_test_get_advance_x10(void) { return si::g_advance_x10; }
uint32_t ecu_sched_test_get_dwell_ticks(void) { return si::g_dwell_ticks; }
uint32_t ecu_sched_test_get_inj_pw_ticks(void) { return si::g_inj_pw_ticks; }
uint32_t ecu_sched_test_get_eoi_lead_deg(void) { return si::g_eoi_lead_deg; }
uint32_t ecu_sched_test_get_calibration_clamp_count(void) { return g_calibration_clamp_count; }
uint32_t ecu_sched_test_get_cycle_schedule_drop_count(void) { return g_cycle_schedule_drop_count; }
uint32_t ecu_sched_test_get_late_event_count(void) { return g_late_event_count; }
uint8_t ecu_sched_test_get_mspark_count(void) { return si::g_mspark_count; }
uint32_t ecu_sched_test_get_mspark_inter_dwell_ticks(void) { return si::g_mspark_inter_dwell_ticks; }
void ecu_sched_test_reset_ccr(void) noexcept {
    ems_test_tim5_ccr3 = 0u; g_evt_count = 0U; g_evt_armed = 0U;
}
// TIM5 event-queue accessors for tests
uint8_t  ecu_sched_test_get_evt_count(void) noexcept { return g_evt_count; }
void     ecu_sched_test_drop_queued_events(void) noexcept {
    ems::hal::CriticalSectionGuard g;
    for (uint8_t i = 0U; i < g_evt_count; ++i) { evt_release_hw(g_evt_queue[i]); }
    g_evt_count = 0U;
    rearm_head();
}
uint32_t ecu_sched_test_get_tim5_ccr3(void)  noexcept { return ems_test_tim5_ccr3; }
void     ecu_sched_test_set_tim5_cnt(uint32_t v) noexcept { ems_test_tim5_cnt = v; }
uint8_t  ecu_sched_test_get_evt(uint8_t index,
                                uint32_t *ts,
                                uint8_t *channel,
                                uint8_t *high) noexcept
{
    if (index >= g_evt_count) { return 0U; }
    if (ts != nullptr) { *ts = g_evt_queue[index].timestamp; }
    if (channel != nullptr) { *channel = g_evt_queue[index].channel; }
    if (high != nullptr) { *high = g_evt_queue[index].high; }
    return 1U;
}
uint32_t ecu_sched_test_get_presync_revs(void) { return g_diag_presync_revs; }
uint32_t ecu_sched_test_get_seq_revs(void) { return g_diag_seq_revs; }

uint8_t ecu_sched_test_ign_pin_level(uint8_t cyl) noexcept
{
    if (cyl > 3U) { return 0xFFu; }
    const uint8_t idx = channel_pin_idx(si::kIgnCh[cyl]);
    if (idx >= 8U) { return 0xFFu; }
    return g_pin_last_state[idx];
}

// Borda crua na fila (as saídas no comparador passam pelo PREARM como no ISR).
void ecu_sched_test_insert_evt(uint32_t ts, uint8_t channel, uint8_t high) noexcept
{
    ems::hal::CriticalSectionGuard guard;
    evt_insert(ts, channel, high);
}

bool ecu_sched_test_queue_dwell(uint8_t cyl, uint32_t delay_us) noexcept
{
    if (cyl > 3U) { return false; }
    if (delay_us == 0U) { delay_us = 3000U; }
    const uint32_t t = scheduler_counter() + ECU_SCHED_US_TO_TICKS(delay_us);
    return arm_channel(si::kIgnCh[cyl], t, ECU_ACT_DWELL_START);
}
#endif

#if !defined(EMS_HOST_TEST)
/**
 * TIM5_IRQHandler — CKP (CH1) + CMP (CH2) + despacho de eventos INJ/IGN (CH3).
 * Fica aqui (e não em hal/stm32h562/timer.cpp) para o HAL não depender de DRV/ENGINE, e junto do
 * despacho (ecu_sched_evt_dispatch) por causa da regra de hot-path do CLAUDE.md.
 * Sobrescreve o alias fraco de startup_stm32h562.cpp.
 */
extern "C" void TIM5_IRQHandler(void)
{
    // Despacho de INJ/IGN PRIMEIRO: um evento que venceu enquanto esta ISR estava pendente (ou durante
    // o trabalho do dente anterior) não espera o tratamento completo do dente (sensors/schedule/prime/
    // misfire, e o rebuild da tabela na volta). O CKP lê o registrador de captura (TIM5_CCR1), não o
    // CNT, então atrasar o tratamento do dente não desloca o ângulo.
    uint32_t sr = TIM5_SR;
    if (sr & TIM_SR_CC3IF) {
        TIM5_SR = ~TIM_SR_CC3IF;
        ecu_sched_evt_dispatch();
    }
    sr = TIM5_SR;
    if (sr & TIM_SR_CC1IF) {
        TIM5_SR = ~TIM_SR_CC1IF;
        ems::drv::ckp_tim5_ch1_isr();
    }
    sr = TIM5_SR;
    if (sr & TIM_SR_CC2IF) {
        TIM5_SR = ~TIM_SR_CC2IF;
        ems::drv::ckp_tim5_ch2_isr();
    }
    // Segunda checagem: o tratamento do dente pode ter inserido/rearmado eventos já vencidos.
    sr = TIM5_SR;
    if (sr & TIM_SR_CC3IF) {
        TIM5_SR = ~TIM_SR_CC3IF;
        ecu_sched_evt_dispatch();
    }
}
#endif
