/**
 * @file ecu_sched_angle.cpp
 * @brief Cold-path angle table builders for the event scheduler.
 *
 * Called only at a crank rev boundary (gap), from the tooth hook — that is, INSIDE the TIM5 IRQ (CKP, CMP and
 * the event dispatch share it), so its cost delays any INJ/IGN event that falls due meanwhile. ~12 us at
 * 250 MHz before the cycle became a template parameter (measured on the bench). Keep it cheap: no runtime
 * division by `cycle` (only 3600 or 7200), no 64-bit division unless the 32-bit product would overflow.
 * Hot path (queue insert/dispatch/GPIO arm) remains in ecu_sched.cpp.
 *
 * Each table entry says WHERE an event is armed (a real tooth + phase) and
 * the angle from that tooth edge to the event, in 1/256 tooth. Only angles
 * live here; durations are applied in time when the event is armed:
 *   SPARK        fires at the angle.
 *   DWELL_START  angle = its SPARK; coil ON at (spark time − dwell ticks).
 *                Armed early enough (estimated dwell + margin) to start on time.
 *   INJ_ON       opens at the angle (SOI = EOI − estimated PW angle);
 *                INJ_OFF is queued at ON + PW ticks — the pulse is exact in
 *                time whatever the speed does meanwhile.
 * Angles in the 12° missing-tooth gap are armed from tooth 57 with an
 * offset up to 3 tooth periods.
 */
#include "engine/ecu_sched_internal.h"

#include "engine/calibration.h"
#include "engine/engine_config.h"
#include "engine/ign_calc.h"

#include <stdint.h>

namespace ems::engine::sched_internal {

AngleEvent_t g_angle_table[ECU_ANGLE_TABLE_SIZE];
uint8_t g_angle_table_count = 0U;
uint32_t g_angle_tooth_mask_lo = 0U;
uint32_t g_angle_tooth_mask_hi = 0U;

void clear_angle_table(void)
{
    g_angle_table_count = 0U;
    g_angle_tooth_mask_lo = 0U;
    g_angle_tooth_mask_hi = 0U;
}

namespace {

constexpr int32_t kToothX10 = 60;        // 6.0° per tooth position
constexpr int32_t kRevX10 = 3600;
constexpr int32_t kMaxDwellSpanX10 = 3000;
// Point events (SPARK, INJ_ON) are armed at least this far before their
// target. Armed on the very tooth they fall on, they would fire after the
// tooth ISR has run (~2-4 us late, 0.08 deg at 3000 rpm); 1.0 deg is >= 24 us
// up to 7000 rpm, well above the ISR latency.
constexpr int32_t kArmLeadX10 = 10;
// The two cycles used as template arguments below (sequential 720°, presync 360°, in 0.1°).
static_assert(static_cast<int32_t>(kCycleDeg * 10U) == 7200, "sequential cycle is 720 deg");
static_assert(kRevX10 == 3600, "presync cycle is one revolution");

// `cycle` is only ever 3600 (presync, one revolution) or 7200 (sequential, 720°): a template constant lets the
// compiler turn every `% cycle` into a multiply instead of a hardware divide. Same expression, so same result.
template <int32_t kCycle>
int32_t wrap(int32_t a) { return ((a % kCycle) + kCycle) % kCycle; }

// Duration (ticks) → crank angle ×10 at the given tooth period (estimate).
// ticks × 60 fits in 32 bits up to 71 582 788 ticks (1.14 s): the 32-bit division is then exactly the 64-bit
// one (and a library call cheaper). Larger durations (never seen: the PW clamp is 6.25 M) keep the 64-bit path.
int32_t ticks_to_x10(uint32_t ticks, uint32_t tooth_ticks)
{
    if (tooth_ticks == 0U) { return 0; }
    if (ticks <= 0xFFFFFFFFU / static_cast<uint32_t>(kToothX10)) {
        return static_cast<int32_t>((ticks * static_cast<uint32_t>(kToothX10)) / tooth_ticks);
    }
    return static_cast<int32_t>((static_cast<uint64_t>(ticks) * kToothX10) / tooth_ticks);
}

// One table entry: armed at trigger angle `arm`, fires at `target` (both ×10,
// cycle-relative). The arming tooth is the last real tooth at or before
// `arm`; the offset is measured from that tooth edge.
template <int32_t kCycle>
void add_entry(int32_t arm, int32_t target, uint8_t ch, uint8_t action)
{
    if (g_angle_table_count >= ECU_ANGLE_TABLE_SIZE) {
        ++g_cycle_schedule_drop_count;
        return;
    }
    arm = wrap<kCycle>(arm);
    const int32_t in_rev = arm % kRevX10;
    int32_t tooth = in_rev / kToothX10;
    if (tooth > 57) { tooth = 57; }                      // gap: arm from tooth 57
    const int32_t tooth_ang = arm - in_rev + tooth * kToothX10;
    const int32_t delta = wrap<kCycle>(target - tooth_ang);

    AngleEvent_t* e = &g_angle_table[g_angle_table_count++];
    e->tooth_index = static_cast<uint8_t>(tooth);
    e->offset_x256 = static_cast<uint16_t>((delta * 256 + kToothX10 / 2) / kToothX10);
    e->phase_A = (kCycle == static_cast<int32_t>(kCycleDeg * 10U))
        ? ((arm < kRevX10) ? ECU_PHASE_A : ECU_PHASE_B)
        : ECU_PHASE_ANY;
    e->channel = ch;
    e->action = action;
    if (tooth < 32) {
        g_angle_tooth_mask_lo |= (1UL << tooth);
    } else {
        g_angle_tooth_mask_hi |= (1UL << (tooth - 32));
    }
}

// `now` = trigger angle of the tooth 0 being processed (the rebuild point).
// An event armed ahead of its target (dwell) whose arming window spans `now`
// is listed twice: at its natural arming point (serves the next cycle) and
// at `now` for this cycle's target — the latter matters when the window
// grew past the rebuild point (accelerating) and the previous table never
// armed it. The hook drops the duplicate when it had.
template <int32_t kCycle>
void table_add(int32_t arm, int32_t target, int32_t now, uint8_t ch, uint8_t action)
{
    add_entry<kCycle>(arm, target, ch, action);
    if (wrap<kCycle>(target - now) < wrap<kCycle>(target - arm)) {
        add_entry<kCycle>(now, target, ch, action);
    }
}

// One coil + one injector for a cylinder whose TDC is at `tdc` (engine ×10).
template <int32_t kCycle>
void add_cylinder(uint8_t cyl, int32_t tdc, int32_t now, int32_t inj_ref,
                  int32_t dwell_span, int32_t pw_x10, int32_t trig_off)
{
    int32_t adv = g_advance_x10 + static_cast<int32_t>(cyl_ign_trim_deg[cyl]) * 10 -
                  g_cyl_retard_x10[cyl];
    // Mesma faixa do avanço total depois de trim por cilindro e knock — constantes
    // partilhadas com ign_calc (SEG-6: literais duplicados divergiam do contrato).
    if (adv > kAdvanceMaxX10) { adv = kAdvanceMaxX10; }
    if (adv < kAdvanceMinX10) { adv = kAdvanceMinX10; }
    const int32_t spark = wrap<kCycle>(tdc - adv - trig_off);
    table_add<kCycle>(spark - dwell_span, spark, now, kIgnCh[cyl], ECU_ACT_DWELL_START);
    table_add<kCycle>(spark - kArmLeadX10, spark, now, kIgnCh[cyl], ECU_ACT_SPARK);

    const int32_t eoi = inj_ref - static_cast<int32_t>(g_eoi_lead_deg) * 10 - trig_off;
    const int32_t soi = wrap<kCycle>(eoi - pw_x10);
    table_add<kCycle>(soi - kArmLeadX10, soi, now, kInjCh[cyl], ECU_ACT_INJ_ON);
}

template <int32_t kCycle, bool kPresync>
void build(const ems::drv::CkpSnapshot& snap)
{
    const int32_t now = (!kPresync && !snap.phase_A) ? kRevX10 : 0;  // this tooth 0
    clear_angle_table();
    const uint32_t tooth_ticks = TOOTH_NS_TO_SCHED_INTERNAL(snap.tooth_period_ns);
    const int32_t dwell_x10 = ticks_to_x10(g_dwell_ticks, tooth_ticks);
    // Arm one tooth + 25 % early: the exact start is computed in time.
    int32_t dwell_span = dwell_x10 + kToothX10 + dwell_x10 / 4;
    if (dwell_span > kMaxDwellSpanX10) { dwell_span = kMaxDwellSpanX10; }
    int32_t pw_x10 = ticks_to_x10(inj_pw_ticks_now(), tooth_ticks);
    if (pw_x10 > kCycle * 9 / 10) { pw_x10 = kCycle * 9 / 10; }
    const int32_t trig_off =
        static_cast<int32_t>(cfg::g_eng_cfg.trigger_tooth0_engine_deg) * 10 + trigger_fine_x10;
    const bool simultaneous = (g_presync_inj_mode == ECU_PRESYNC_INJ_SIMULTANEOUS);

    for (uint8_t cyl = 0U; cyl < cfg::kCylinderCount; ++cyl) {
        int32_t tdc = static_cast<int32_t>(cfg::cyl_tdc_deg(cyl)) * 10;
        if (kPresync) { tdc %= kRevX10; }
        // Presync: wasted spark (each coil at its own TDC mod 360) and two
        // openings per cycle; simultaneous mode times all injectors to cyl 0.
        const int32_t inj_ref = (kPresync && simultaneous) ? 0 : tdc;
        add_cylinder<kCycle>(cyl, tdc, now, inj_ref, dwell_span, pw_x10, trig_off);
    }
}

}  // namespace

void rebuild_sequential_cycle(const ems::drv::CkpSnapshot& snap)
{
    static_assert(cfg::kCylinderCount == 4u, "ign/inj channel tables are 4-cyl");
    g_knock_sequential = 1U;
    build<7200, false>(snap);
}

void rebuild_presync_revolution(const ems::drv::CkpSnapshot& snap)
{
    g_knock_sequential = 0U;
    build<3600, true>(snap);
}

}  // namespace ems::engine::sched_internal
