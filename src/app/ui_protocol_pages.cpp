#include "hal/critical_section.h"
#include "app/ui_protocol.h"
#include "app/ui_protocol_internal.h"
#include "app/datalog.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "app/can_stack.h"
#include "app/can_rx_map.h"
#include "hal/flex_fuel.h"
#include "drv/ckp.h"
#include "drv/sensors.h"
#include "engine/calibration.h"
#include "engine/ecu_sched.h"
#include "engine/etb_control.h"
#include "engine/fuel_calc.h"
#include "engine/torque_manager.h"
#include "engine/map_estimator.h"
#include "engine/misfire_detect.h"
#include "app/status_bits.h"
#include "engine/ign_calc.h"
#include "engine/math_utils.h"
#include "engine/output_test.h"
#include "hal/timer.h"
#include "engine/constants.h"
#include "engine/table3d.h"
#include "hal/crc32.h"
#include "hal/flash.h"
#include "engine/engine_config.h"

// page0 layout guards: CAN RX map 216..251 | duty/DFCO/knock 252..257 |
// capture polarity 258 | DFCO ramp 259..260 | MAP window 264..269.
// A collision must not compile.
static constexpr uint16_t kPage0MapWindowOff = 264u;
static_assert(ems::engine::kCapturePolarityPage0Off == 258u &&
              ems::engine::kDecelCutRampMsPage0Off == 259u, "page0 258..260 moved");
static_assert(kPage0MapWindowOff >= ems::engine::kDecelCutRampMsPage0Off + 2u,
              "MAP window overlaps DFCO ramp / capture polarity");
static_assert(ems::engine::kTimingPage0Off >= kPage0MapWindowOff + 6u &&
              ems::engine::kTimingPage0Off + 6u <= 512u, "timing light overlaps page0");
static_assert(ems::engine::kDriveabilityPage0Off >= ems::engine::kTimingPage0Off + 6u &&
              ems::engine::kDriveabilityPage0End <= 512u, "driveability overlaps timing light / page0");
static_assert(ems::app::kCanRxMapPage0Off + ems::app::kCanRxMapPage0Len <= 252u,
              "CAN RX map overlaps page0 bytes 252+");
static_assert(kPage0MapWindowOff + 6u <= 512u, "MAP window outside page0");

namespace ems::app::ui_detail {

void enter_critical() noexcept {
    ems::hal::critical_enter();
}

void exit_critical() noexcept {
    ems::hal::critical_exit();
}

uint16_t page_size(uint8_t page) noexcept {
    if (page == 0x00u) { return 512u; }
    if (page == 0x04u) { return static_cast<uint16_t>(sizeof(g_page4_lambda)); }
    if (page == 0x01u) { return static_cast<uint16_t>(sizeof(g_page1_ve)); }
    if (page == 0x02u) { return static_cast<uint16_t>(sizeof(g_page2_spark)); }
    if (page == 0x05u) { return 256u; }
    if (page == 0x03u) {
        return static_cast<uint16_t>(sizeof(g_page3_rt));
    }
    if (page == 0x06u) { return static_cast<uint16_t>(sizeof(g_page6_xtau)); }
    if (page == 0x07u) { return static_cast<uint16_t>(sizeof(g_page7_dwell2d)); }
    if (page == 0x08u) { return static_cast<uint16_t>(sizeof(g_page8_pedalmap)); }
    if (page == 0x09u) { return static_cast<uint16_t>(sizeof(g_page9_boost)); }
    if (page == 0x0Au) { return static_cast<uint16_t>(sizeof(g_page10_ltft)); }
    if (page == 0x0Bu) { return static_cast<uint16_t>(sizeof(g_page11_axes)); }
    if (page == 0x0Cu) { return static_cast<uint16_t>(sizeof(g_page12_ltft_accum)); }
    if (page == 0x0Du) { return static_cast<uint16_t>(sizeof(g_page13_sensorcal)); }
    return 0u;
}

uint8_t* page_ptr(uint8_t page) noexcept {
    if (page == 0x00u) { return g_page0; }
    if (page == 0x01u) { return g_page1_ve; }
    if (page == 0x02u) { return g_page2_spark; }
    if (page == 0x03u) { return g_page3_rt; }
    if (page == 0x04u) { return g_page4_lambda; }
    if (page == 0x05u) { return g_page5_corr; }
    if (page == 0x06u) { return g_page6_xtau; }
    if (page == 0x07u) { return g_page7_dwell2d; }
    if (page == 0x08u) { return g_page8_pedalmap; }
    if (page == 0x09u) { return g_page9_boost; }
    if (page == 0x0Au) { return g_page10_ltft; }
    if (page == 0x0Bu) { return g_page11_axes; }
    if (page == 0x0Cu) { return g_page12_ltft_accum; }
    if (page == 0x0Du) { return g_page13_sensorcal; }
    return nullptr;
}

uint8_t normalize_page_id(uint8_t page) noexcept {
    if (page >= static_cast<uint8_t>('0') && page <= static_cast<uint8_t>('9')) {
        return static_cast<uint8_t>(page - static_cast<uint8_t>('0'));
    }
    return page;
}

bool tx_push(uint8_t byte) noexcept {
    enter_critical();
    const uint16_t next = static_cast<uint16_t>((g_tx_head + 1u) & kTxMask);
    bool ok = false;
    if (next != g_tx_tail) {
        g_tx_buf[g_tx_head] = byte;
        g_tx_head = next;
        ok = true;
    }
    exit_critical();
    return ok;
}

void tx_push_bytes(const uint8_t* ptr, uint16_t len) noexcept {
    // COM-2: resposta legacy atómica — só envia se couber INTEIRA no ring TX. Uma
    // resposta parcial truncava o framing (sem length/CRC no legacy) e dessincronizava
    // o host, que podia então enviar comandos absorvidos como dados de calibração ('w').
    // Sem espaço, descarta a resposta inteira → timeout limpo do host. O envelope TS
    // já faz este check (ui_protocol_envelope.cpp); aqui alinha o caminho legacy.
    if (tx_free() < len) {
        return;
    }
    for (uint16_t i = 0u; i < len; ++i) {
        if (!tx_push(ptr[i])) {
            return;
        }
    }
}

bool rx_pop(uint8_t& byte) noexcept {
    bool ok = false;
    enter_critical();
    if (g_rx_head != g_rx_tail) {
        byte = g_rx_buf[g_rx_tail];
        g_rx_tail = static_cast<uint16_t>((g_rx_tail + 1u) & kRxMask);
        ok = true;
    } else {
        g_rx_flag = false;
    }
    exit_critical();
    return ok;
}

// COM-3: bytes RX pendentes no ring. ui_process tem orçamento por passagem; o main
// loop (e os testes) bombeiam até isto ser false para processar frames > orçamento.
bool rx_pending() noexcept {
    return g_rx_head != g_rx_tail;
}

void write_u32_le(uint8_t* dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
}

void update_realtime_page() noexcept {
    ems::app::UiRealtimeData rt = {};
    const ems::drv::CkpSnapshot c = ems::drv::ckp_snapshot();
    const ems::drv::SensorData s = ems::drv::sensors_get();  // cópia atômica

    rt.rpm = static_cast<uint16_t>((c.rpm_x10 > 655350u) ? 65535u : (c.rpm_x10 / 10u));
    rt.map_bar_x100 = ems::engine::clamp_u8(s.map_bar_x1000 / 10u);
    rt.tps_pct = ems::engine::clamp_u8(s.etb_tps_pct_x10 / 10u);

    rt.clt_p40 = static_cast<uint8_t>(ems::engine::clamp_i16((static_cast<int32_t>(s.clt_degc_x10) / 10) + 40, static_cast<int16_t>(0), static_cast<int16_t>(255)));
    rt.iat_p40 = static_cast<uint8_t>(ems::engine::clamp_i16((static_cast<int32_t>(s.iat_degc_x10) / 10) + 40, static_cast<int16_t>(0), static_cast<int16_t>(255)));

    // WBO2 via CAN (lambda × 1000); ÷5 para caber em uint8_t até λ=1.275
    // (÷4 saturava em 1.020 — o default 1050 exibia 1.02 no dashboard)
    rt.o2_mv_d4 = ems::engine::clamp_u8(ems::app::can_stack_lambda_milli() / 5u);
    rt.pw1_ms_x10  = g_rt_pw_ms_x10;
    rt.advance_p40 = static_cast<uint8_t>(ems::engine::clamp_i16(static_cast<int32_t>(g_rt_advance_deg) + 40, static_cast<int16_t>(0), static_cast<int16_t>(255)));
    rt.ve          = g_page1_ve[0];
    rt.stft_p100   = g_rt_stft_p100;
    // VE interpolado vivo (get_ve no ponto rpm×map atual) — rt.ve só expõe VE[0][0].
    // Live VE at the current point; a MAP sensor in fault reads 0, clamp to
    // the table axis range like the fuel path does.
    rt.reserved[49] = ems::engine::get_ve(
        c.rpm_x10, ems::engine::clamp_u16(static_cast<uint16_t>(s.map_bar_x1000 / 10u), 10u, 300u));

    uint16_t status = 0u;
    if (c.state == ems::drv::SyncState::FULL_SYNC) {
        status |= ems::app::STATUS_SYNC_FULL;
    }
    if (c.phase_A) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_PHASE_A);
    }
    if (s.fault_bits != 0u || s.vbatt_fault) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_SENSOR_FAULT);
    }
    if (g_rt_sched_late_events != 0u) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_SCHED_LATE);
    }
    if (g_rt_sched_cycle_schedule_drop_count != 0u) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_SCHED_DROP);
    }
    if (g_rt_sched_calibration_clamp_count != 0u) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_SCHED_CLAMP);
    }
    if (ems::app::can_stack_wbo2_fault()) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_WBO2_FAULT);
    }
    if (ecu_sched_is_sequential()) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_IGN_SEQUENTIAL);
    }
    if (g_rt_rev_limit_active) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_REV_LIMIT);
    }
    // Launch / TC from torque_manager latches (updated every ETB 2 ms tick).
    const uint8_t launch_act = ems::engine::torque_manager_get_launch_active();
    const uint16_t tc_red = ems::engine::torque_manager_get_tc_reduction();
    const int16_t spark_ret = ems::engine::torque_manager_get_spark_retard();
    if (launch_act != 0u) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_LAUNCH_ACTIVE);
    }
    if (tc_red > 0u) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_TC_ACTIVE);
    }
    if (ems::drv::sensors_is_bench_mode()) {
        status = static_cast<uint16_t>(status | ems::app::STATUS_BENCH_MODE);
    }
    rt.status_bits = status;
    write_u32_le(&rt.reserved[0], g_rt_sched_late_events);
    rt.reserved[4] = g_rt_lambda_target_d4;
    rt.reserved[5] = static_cast<uint8_t>(g_rt_ltft_pct);
    const uint32_t cmp_glitch_cnt = ems::drv::ckp_get_cmp_glitch_count();
    rt.reserved[6] = cmp_glitch_cnt > 255u ? 255u : static_cast<uint8_t>(cmp_glitch_cnt);
    // Gate do sequencial: cmp_confirms (0/1/2). Torna observável no dash porquê a
    // transição wasted→sequencial ocorre ou não (0=CMP ausente/rejeitado, 2=confirmado).
    rt.reserved[7] = c.cmp_confirms;
    rt.reserved[8] = 0u;  // spare (was the TLE8888 fault bitmap; no TLE8888)
    rt.reserved[9] = ems::hal::flex_fuel_valid()
                    ? ems::hal::flex_fuel_ethanol_pct() : 0u;
    write_u32_le(&rt.reserved[10], g_rt_sched_cycle_schedule_drop_count);
    write_u32_le(&rt.reserved[14], g_rt_sched_calibration_clamp_count);
    // reserved[18..21] (abs 32..35): install / calibration aids.
    //   [18] engine config reject mask (engine_config.h), [19] bit0 timing light,
    //   [20..21] advance sent to the coils, 0.1° signed.
    //   [22..29] datalog SD (abaixo); era o fingerprint do TLE8888 e bytes livres.
    rt.reserved[18] = ems::engine::cfg::engine_config_reject_mask();
    rt.reserved[19] = ems::engine::timing_light_enable;
    rt.reserved[20] = static_cast<uint8_t>(static_cast<uint16_t>(g_rt_advance_x10) & 0xFFu);
    rt.reserved[21] = static_cast<uint8_t>(static_cast<uint16_t>(g_rt_advance_x10) >> 8u);
    // [22..29] (abs 36..43): datalog SD. sd_state<<4 | datalog_state; flags (ligado, taxa, erros);
    // blocos gravados (u32); amostras descartadas (u16, satura).
    {
        const ems::app::DatalogStats dl = ems::app::datalog_stats();
        const uint32_t errs = (dl.write_errors > 31u) ? 31u : dl.write_errors;
        rt.reserved[22] = static_cast<uint8_t>((dl.sd_state << 4u) | (static_cast<uint8_t>(dl.state) & 0x0Fu));
        rt.reserved[23] = static_cast<uint8_t>((dl.enabled ? 1u : 0u) | (dl.rate_code << 1u) | (errs << 3u));
        write_u32_le(&rt.reserved[24], dl.blocks_written);
        const uint32_t dropped = (dl.records_dropped > 0xFFFFu) ? 0xFFFFu : dl.records_dropped;
        rt.reserved[28] = static_cast<uint8_t>(dropped & 0xFFu);
        rt.reserved[29] = static_cast<uint8_t>(dropped >> 8u);
    }
    const uint8_t inj_mode = ::ecu_sched_is_sequential() ? 2u
                            : ::ecu_sched_presync_inj_mode();
    rt.reserved[30] = static_cast<uint8_t>((inj_mode << 4u) | (g_rt_sync_state_raw & 0x0Fu));
    // reserved[30] bits: [7:4]=inj_mode (0=simultaneous,1=semi_seq,2=sequential),
    //                     [3:0]=sync_state (0=WAIT_GAP..3=LOSS_OF_SYNC)
    // reserved[31..34]: was IVC clamp (always 0) — reused for torque RT (layout stable size):
    //   [31..32] tc_reduction_pct_x10 (u16 LE, 0–1000)
    //   [33]     spark_retard_deg (u8, 0–30)
    //   [34]     sensors fault_bits (bitmask SensorId 0..7)
    rt.reserved[31] = static_cast<uint8_t>(tc_red & 0xFFu);
    rt.reserved[32] = static_cast<uint8_t>((tc_red >> 8u) & 0xFFu);
    {
        int16_t sr = spark_ret;
        if (sr < 0) { sr = 0; }
        if (sr > 30) { sr = 30; }
        rt.reserved[33] = static_cast<uint8_t>(sr);
    }
    rt.reserved[34] = s.fault_bits;
    write_u32_le(&rt.reserved[35], g_rt_loop2ms_last_us);
    write_u32_le(&rt.reserved[39], g_rt_loop2ms_max_us);
    // ADC bruto p/ calibração (AN1=APP1, AN2=APP2, AN3=ETB TPS1, AN4=ETB TPS2)
    rt.reserved[43] = static_cast<uint8_t>(s.an1_raw & 0xFFu);
    rt.reserved[44] = static_cast<uint8_t>((s.an1_raw >> 8u) & 0xFFu);
    rt.reserved[45] = static_cast<uint8_t>(s.an2_raw & 0xFFu);
    rt.reserved[46] = static_cast<uint8_t>((s.an2_raw >> 8u) & 0xFFu);
    rt.reserved[47] = static_cast<uint8_t>(s.an3_raw & 0xFFu);
    rt.reserved[48] = static_cast<uint8_t>((s.an3_raw >> 8u) & 0xFFu);
    rt.reserved[50] = static_cast<uint8_t>(s.an4_raw & 0xFFu);
    rt.reserved[51] = static_cast<uint8_t>((s.an4_raw >> 8u) & 0xFFu);
    rt.map_fused_bar_x100 = g_rt_map_fused_bar_x100;
    rt.net_pw_us = g_rt_net_pw_us;

    // Diagnóstico CKP/CMP: bordas cruas + idade da última borda (TIM5 62.5MHz
    // → ms). last_tick==0 = nenhuma borda desde o boot → idade saturada.
    write_u32_le(&rt.ckpcmp_diag[0], ems::drv::g_diag_isr_count);
    write_u32_le(&rt.ckpcmp_diag[4], ems::drv::g_diag_cmp_isr_count);
    write_u32_le(&rt.ckpcmp_diag[8], c.tooth_period_ns);
    const uint32_t now_ticks = ems::hal::tim5_count();
    const auto edge_age_ms = [now_ticks](uint32_t last_tick) -> uint16_t {
        if (last_tick == 0u) { return 65535u; }
        const uint32_t age = (now_ticks - last_tick) / 62500u;  // ticks → ms
        return age > 65535u ? 65535u : static_cast<uint16_t>(age);
    };
    const uint16_t ckp_age = edge_age_ms(ems::drv::g_diag_last_ckp_edge_tick);
    const uint16_t cmp_age = edge_age_ms(ems::drv::g_diag_last_cmp_edge_tick);
    rt.ckpcmp_diag[12] = static_cast<uint8_t>(ckp_age & 0xFFu);
    rt.ckpcmp_diag[13] = static_cast<uint8_t>(ckp_age >> 8u);
    rt.ckpcmp_diag[14] = static_cast<uint8_t>(cmp_age & 0xFFu);
    rt.ckpcmp_diag[15] = static_cast<uint8_t>(cmp_age >> 8u);

    std::memcpy(g_page3_rt, &rt, sizeof(rt));
}

void reset_parser() noexcept {
    g_state = ParseState::IDLE;
    g_cmd_page = 0u;
    g_cmd_off = 0u;
    g_cmd_len = 0u;
    g_arg_pos = 0u;
    g_write_pos = 0u;
    g_write_ram_only = false;
    g_env_size = 0u;
    g_env_pos = 0u;
    g_env_rx_crc = 0u;
    g_env_crc_pos = 0u;
}

// ── Teste de saídas ('T') ───────────────────────────────────────────────────
// Formato: 'T' + subcmd(1) + arg1(1) + arg2(u16 LE). Resposta: 1 byte ACK,
// excepto STATUS (0x03) → 4 bytes {active, abort_reason, keepalive_s, busy}.

// Executes one test sub-command. Writes the reply to out (1 ACK byte, or
// 4 status bytes for STATUS) and returns its length.
uint8_t test_cmd_exec(const uint8_t args[4], uint8_t out[4]) noexcept {
    const uint8_t sub  = args[0];
    const uint8_t a1   = args[1];
    const uint16_t a2  = static_cast<uint16_t>(args[2] |
                         (static_cast<uint16_t>(args[3]) << 8u));
    bool ok = false;
    switch (sub) {
        case 0x00u:  // EXIT
            ems::engine::output_test_exit();
            ok = true;
            break;
        case 0x01u:  // ENTER (magic contra armamento acidental por ruído)
            ok = (a2 == kTestEnterMagic) && ems::engine::output_test_enter();
            break;
        case 0x02u:  // KEEPALIVE
            ok = ems::engine::output_test_active();
            ems::engine::output_test_keepalive();
            break;
        case 0x03u:  // STATUS — 4 bytes, sem ACK
            ems::engine::output_test_status(out);
            return 4u;
        case 0x10u: ok = ems::engine::output_test_fire_injector(a1, a2); break;
        case 0x11u: ok = ems::engine::output_test_fire_coil(a1, a2); break;
        case 0x20u: ok = ems::engine::output_test_set_pump(a1 != 0u); break;
        case 0x21u: ok = ems::engine::output_test_set_fan(a1 != 0u); break;
        case 0x30u: ok = ems::engine::output_test_set_vvt(a1, a2); break;
        case 0x40u: ok = ems::engine::output_test_set_etb(static_cast<int16_t>(a2)); break;
        case 0x41u: ok = ems::engine::output_test_set_ewg(static_cast<int16_t>(a2)); break;
        default: break;
    }
    out[0] = ok ? kAckOk : kAckErr;
    return 1u;
}

void handle_test_cmd() noexcept {
    uint8_t out[4];
    tx_push_bytes(out, test_cmd_exec(g_test_args, out));
}

bool bounds_ok(uint8_t page, uint16_t off, uint16_t len) noexcept {
    const uint16_t psize = page_size(page);
    if (psize == 0u) {
        return false;
    }
    if (off > psize) {
        return false;
    }
    if (len > static_cast<uint16_t>(psize - off)) {
        return false;
    }
    return true;
}

bool command_bounds_ok() noexcept {
    return bounds_ok(g_cmd_page, g_cmd_off, g_cmd_len);
}

// Burn de Flash só com o motor comprovadamente parado (CLAUDE.md: não gravar Flash
// com motor girando; errata ES0565: a 1ª erase/program pode congelar o fetch).
// rpm_x10 vale 0 sem sync (WAIT_GAP/LOSS_OF_SYNC), então o gate também exige ausência
// de atividade do virabrequim (ckp_engine_still), sem limiar de RPM.
bool burn_rpm_safe() noexcept {
    return ems::drv::ckp_engine_still(ems::hal::tim5_count());
}

void sync_page_from_table(uint8_t page) noexcept {
    if (page == 0x00u) {
        // Popula bytes 2-15 do buffer UI a partir de g_eng_cfg.
        // Byte 0: reserved (was IVC ABDC; unused after EOI targeting).
        ems::engine::cfg::engine_config_serialize(g_page0, 16u);
        g_page0[0] = 0u;
        // Bytes 16-55: calibração de sensores APP/ETB/TPS + plausibilidade
        ems::engine::sync_etb_calibration_to_page(g_page0 + 16, 40u);
        // Bytes 56-63: trim de combustível e ignição por cilindro (int8 × 4 cada)
        std::memcpy(g_page0 + 56, ems::engine::cyl_fuel_trim_pct, 4u);
        std::memcpy(g_page0 + 60, ems::engine::cyl_ign_trim_deg,  4u);
        // Bytes 64-65: janela de dente CMP
        g_page0[64] = ems::engine::cmp_window_open_tooth;
        g_page0[65] = ems::engine::cmp_window_close_tooth;
        // Bytes 66-99: dirigibilidade (anti-jerk, rev limit, decel cut, LTFT)
        std::memcpy(g_page0 + 66, &ems::engine::antijerk_tpsdot_threshold_x10, 2u);
        std::memcpy(g_page0 + 68, &ems::engine::antijerk_retard_deg,            2u);
        g_page0[70] = ems::engine::antijerk_decay_x10ms;
        g_page0[71] = ems::engine::ckp_skip_pulses_after_gap;  // era pad (0 = off)
        std::memcpy(g_page0 + 72, &ems::engine::rev_limit_rpm_x10,         4u);
        std::memcpy(g_page0 + 76, &ems::engine::rev_limit_soft_window_x10, 4u);
        // Offsets 80-85: closed-loop enable / LEARN burn / post-start / LTFT min RPM
        g_page0[80] = ems::engine::closed_loop_enable;
        g_page0[81] = ems::engine::ltft_apply_burn_ve;
        std::memcpy(g_page0 + 82, &ems::engine::closed_loop_post_start_s, 2u);
        std::memcpy(g_page0 + 84, &ems::engine::ltft_adapt_min_rpm_x10,   2u);
        std::memcpy(g_page0 + 86, &ems::engine::ltft_add_pw_threshold_us,  2u);
        std::memcpy(g_page0 + 88, &ems::engine::decel_cut_tps_threshold_x10, 2u);
        std::memcpy(g_page0 + 90, &ems::engine::decel_cut_entry_rpm_x10,   4u);
        std::memcpy(g_page0 + 94, &ems::engine::decel_cut_exit_rpm_x10,    4u);
        std::memcpy(g_page0 + 98, &ems::engine::decel_cut_min_clt_x10,     2u);
        // Bytes 100-105: marcha lenta ETB
        std::memcpy(g_page0 + 100, &ems::engine::etb_idle_rpm_target,       2u);
        std::memcpy(g_page0 + 102, &ems::engine::etb_idle_min_opening_x10,  2u);
        std::memcpy(g_page0 + 104, &ems::engine::etb_idle_max_opening_x10,  2u);
        // Bytes 106-121: idle RPM target vs CLT (8 × int16 CLT + 8 × uint16 RPM)
        std::memcpy(g_page0 + 106, ems::engine::iac_clt_axis_x10,        16u);
        std::memcpy(g_page0 + 122, ems::engine::iac_idle_target_rpm_x10, 16u);
        // Byte 138: WBO2 CAN ID (uint16)
        std::memcpy(g_page0 + 138, &ems::engine::wbo2_can_id, 2u);
        // Bytes 140-145: STFT closed-loop tuning
        std::memcpy(g_page0 + 140, &ems::engine::stft_kp_x100,       2u);
        std::memcpy(g_page0 + 142, &ems::engine::stft_ki_x1000,      2u);
        std::memcpy(g_page0 + 144, &ems::engine::stft_clamp_pct_x10, 2u);
        // Bytes 146-153: X-τ auto-calibration limits
        std::memcpy(g_page0 + 146, &ems::engine::xtau_x_min_q8,  2u);
        std::memcpy(g_page0 + 148, &ems::engine::xtau_x_max_q8,  2u);
        std::memcpy(g_page0 + 150, &ems::engine::xtau_tau_min,    2u);
        std::memcpy(g_page0 + 152, &ems::engine::xtau_tau_max,    2u);
        // Bytes 154-163: EWG position PID + sensor cal
        std::memcpy(g_page0 + 154, &ems::engine::ewg_kp_x10,       2u);
        std::memcpy(g_page0 + 156, &ems::engine::ewg_ki_x10,       2u);
        std::memcpy(g_page0 + 158, &ems::engine::ewg_kd_x10,       2u);
        std::memcpy(g_page0 + 160, &ems::engine::ewg_pos_min_raw,  2u);
        std::memcpy(g_page0 + 162, &ems::engine::ewg_pos_max_raw,  2u);
        std::memcpy(g_page0 + 170, &ems::engine::mspark_max_rpm_x10, 2u);
        g_page0[172] = ems::engine::mspark_count;
        std::memcpy(g_page0 + 173, &ems::engine::mspark_dwell_pct, 2u);
        // Versão do layout de calibração — gate do boot contra blobs de
        // tabela com dimensão antiga (ver kCalLayoutVersion em table3d.h).
        g_page0[ems::engine::kCalLayoutVersionOffset] = ems::engine::kCalLayoutVersion;
        // LTFT authority / rates (176-183)
        std::memcpy(g_page0 + 176, &ems::engine::ltft_mult_clamp_pct_x10, 2u);
        std::memcpy(g_page0 + 178, &ems::engine::ltft_add_clamp_us,       2u);
        g_page0[180] = ems::engine::ltft_learn_div;
        g_page0[181] = ems::engine::ltft_commit_gain_pct;
        std::memcpy(g_page0 + 182, &ems::engine::ltft_max_step_x10,       2u);
        g_page0[184] = ems::engine::ltft_adapt_enable;
        // LEARN thresholds 185-190
        std::memcpy(g_page0 + 185, &ems::engine::ltft_learn_ready_hits, 2u);
        g_page0[187] = ems::engine::ltft_learn_max_err_x1000;
        g_page0[188] = ems::engine::ltft_learn_ready_max_mean_err;
        g_page0[189] = ems::engine::ltft_learn_ready_min_stft_x10;
        g_page0[190] = ems::engine::ltft_learn_ready_max_stft_x10;
        // Launch + TC (191-215, layout v5)
        ems::engine::launch_tc_serialize_to_page0(g_page0, sizeof(g_page0));
        // CAN RX map: gear / vehicle speed / driven wheel (216-251)
        ems::app::can_rx_map_serialize_to_page0(g_page0, sizeof(g_page0));
        // MAP janela angular por cilindro (264-269)
        g_page0[kPage0MapWindowOff + 0u] = ems::engine::map_window_enable;
        g_page0[kPage0MapWindowOff + 1u] = ems::engine::map_window_use_for_fuel;
        std::memcpy(g_page0 + kPage0MapWindowOff + 2u, &ems::engine::map_window_open_deg, 2u);
        std::memcpy(g_page0 + kPage0MapWindowOff + 4u, &ems::engine::map_window_len_deg,  2u);
        // Duty INJ + gates DFCO + knock morto (252-257)
        g_page0[252] = ems::engine::inj_duty_max_pct;
        g_page0[253] = ems::engine::inj_duty_tol_ms10;
        std::memcpy(g_page0 + 254, &ems::engine::decel_cut_map_max_bar_x100, 2u);
        g_page0[256] = ems::engine::decel_cut_gear_inhibit_ms10;
        g_page0[257] = ems::engine::knock_dead_min_p2p;
        // 258: polaridade captura CKP/CMP (bit0/bit1 = falling)
        g_page0[ems::engine::kCapturePolarityPage0Off] = ems::engine::capture_polarity;
        ems::engine::serialize_page0_timing(g_page0, sizeof(g_page0));
        ems::engine::driveability_serialize_to_page0(g_page0, sizeof(g_page0));
        std::memcpy(g_page0 + ems::engine::kDecelCutRampMsPage0Off,
                    &ems::engine::decel_cut_ramp_ms, 2u);
    } else if (page == 0x01u) {
        std::memcpy(g_page1_ve, ems::engine::ve_table, sizeof(g_page1_ve));
    } else if (page == 0x02u) {
        std::memcpy(g_page2_spark, ems::engine::spark_table, sizeof(g_page2_spark));
    } else if (page == 0x04u) {
        std::memcpy(g_page4_lambda, ems::engine::lambda_target_table_x1000, sizeof(g_page4_lambda));
    } else if (page == 0x05u) {
        uint8_t* p = g_page5_corr;
        std::memcpy(p +   0, ems::engine::clt_corr_axis_x10,          16u);
        std::memcpy(p +  16, ems::engine::clt_corr_x256,              16u);
        std::memcpy(p +  32, ems::engine::iat_corr_axis_x10,          16u);
        std::memcpy(p +  48, ems::engine::iat_corr_x256,              16u);
        std::memset(p + 64, 0, 32u);  // 64-95 reserved (dead warmup curve removed)
        std::memcpy(p +  96, ems::engine::vbatt_corr_axis_mv,         16u);
        std::memcpy(p + 112, ems::engine::injector_dead_time_us,      16u);
        std::memcpy(p + 128, ems::engine::ae_clt_corr_axis_x10,       16u);
        std::memcpy(p + 144, ems::engine::ae_clt_sens,                16u);
        std::memcpy(p + 160, ems::engine::dwell_vbatt_axis_mv,        16u);
        std::memcpy(p + 176, ems::engine::dwell_ms_x10_table,         16u);
        std::memcpy(p + 192, ems::engine::lambda_delay_rpm_axis_x10,  12u);
        std::memcpy(p + 204, ems::engine::lambda_delay_load_axis_bar_x100, 12u);
        std::memcpy(p + 216, ems::engine::lambda_delay_ms_table,      18u);
        std::memcpy(p + 234, &ems::engine::ae_tpsdot_threshold_x10, 2u);
        {
            // Round-trip estável com heurística de load (≤64 = ticks legados):
            // grava ticks = ms/2 quando cabe em ≤64; senão grava ms (>64).
            uint16_t taper_out = ems::engine::ae_taper_ms;
            if (taper_out >= 2u && (taper_out % 2u) == 0u &&
                (taper_out / 2u) <= 64u) {
                taper_out = static_cast<uint16_t>(taper_out / 2u);
            }
            std::memcpy(p + 236, &taper_out, 2u);
        }
        std::memcpy(p + 238, &ems::engine::ae_max_pw_us,            2u);
        std::memcpy(p + 240, &ems::engine::idle_spark_tps_max_x10,             2u);
        std::memcpy(p + 242, &ems::engine::idle_spark_map_max_bar_x100,             2u);
        std::memcpy(p + 244, &ems::engine::idle_spark_rpm_min_x10,             2u);
        std::memcpy(p + 246, &ems::engine::idle_spark_window_above_target_x10, 2u);
        std::memcpy(p + 248, &ems::engine::idle_spark_deadband_rpm_x10,        2u);
        std::memcpy(p + 250, &ems::engine::idle_spark_rpm_per_deg_x10,         2u);
        std::memcpy(p + 252, &ems::engine::idle_spark_retard_limit_deg,        2u);
        std::memcpy(p + 254, &ems::engine::idle_spark_advance_limit_deg,       2u);
    } else if (page == 0x06u) {
        uint8_t* p = g_page6_xtau;
        std::memset(p, 0, sizeof(g_page6_xtau));
        std::memcpy(p +  0, ems::engine::xtau_clt_axis_x10,     16u);
        std::memcpy(p + 16, ems::engine::xtau_x_fraction_q8,    16u);
        std::memcpy(p + 32, ems::engine::xtau_tau_cycles,       16u);
        std::memcpy(p + 48, ems::engine::ae_tpsdot_axis_x10,     8u);
        std::memcpy(p + 56, ems::engine::ae_pw_adder_us,         8u);
        std::memcpy(p + 64, &ems::engine::crank_enter_rpm_x10,    2u);
        std::memcpy(p + 66, &ems::engine::crank_exit_rpm_x10,     2u);
        std::memcpy(p + 68, &ems::engine::crank_spark_deg,        2u);
        std::memcpy(p + 70, &ems::engine::crank_min_pw_us,        2u);
        std::memcpy(p + 72, &ems::engine::crank_prime_tooth,      2u);
        std::memcpy(p + 74, &ems::engine::crank_prime_max_pw_us,  2u);
        std::memcpy(p + 76, &ems::engine::inj_small_pulse_break_us, 2u);
        p[78] = ems::engine::inj_small_pulse_rate_q8;
        // Tabela EOI 2D (79-114, RPM×CLT) — page6, não page0 / não magic v6.
        std::memcpy(p + 79, ems::engine::eoi_rpm_axis_x10, 12u);
        std::memcpy(p + 91, ems::engine::eoi_clt_axis_x10, 6u);
        std::memcpy(p + 97, ems::engine::eoi_table_deg,    18u);
    } else if (page == 0x07u) {
        uint8_t* p = g_page7_dwell2d;
        std::memset(p, 0, sizeof(g_page7_dwell2d));
        std::memcpy(p + 0,  ems::engine::dwell_rpm_axis_rpm,  8u);
        std::memcpy(p + 8,  ems::engine::dwell_rpm_factor_q8, 8u);
        std::memcpy(p + 16, &ems::engine::spark_skip_window_rpm_x10, 2u);
        p[18] = ems::engine::spark_skip_max_q8;
    } else if (page == 0x08u) {
        std::memcpy(g_page8_pedalmap, ems::engine::etb_pedal_map, sizeof(g_page8_pedalmap));
    } else if (page == 0x09u) {
        std::memcpy(g_page9_boost, ems::engine::boost_target_bar_x1000, sizeof(g_page9_boost));
    } else if (page == 0x0Au) {
        constexpr uint8_t  kN   = ems::engine::kTableAxisSize;
        constexpr uint8_t  kNA  = ems::engine::kLtftAddAxisSize;
        constexpr uint16_t kOffAdd = ems::engine::kTableCells;
        for (uint8_t m = 0u; m < kN; ++m) {
            for (uint8_t r = 0u; r < kN; ++r) {
                g_page10_ltft[m * kN + r] = static_cast<uint8_t>(
                    ems::hal::nvm_read_ltft(r, m));
            }
        }
        for (uint8_t m = 0u; m < kNA; ++m) {
            for (uint8_t r = 0u; r < kNA; ++r) {
                g_page10_ltft[kOffAdd + m * kNA + r] = static_cast<uint8_t>(
                    ems::hal::nvm_read_ltft_add(r, m));
            }
        }
    } else if (page == 0x0Bu) {
        uint16_t rpm[ems::engine::kTableAxisSize];
        uint16_t load[ems::engine::kTableAxisSize];
        ems::engine::table_axes_get(rpm, load);
        constexpr uint16_t kAxisBytes = 2u * ems::engine::kTableAxisSize;
        std::memcpy(g_page11_axes + 0,          rpm,  kAxisBytes);
        std::memcpy(g_page11_axes + kAxisBytes, load, kAxisBytes);
    } else if (page == 0x0Du) {
        // Curvas NTC: CLT[128] seguido de IAT[128], int16 LE, °C×10.
        int16_t clt[ems::drv::kNtcCurvePoints];
        int16_t iat[ems::drv::kNtcCurvePoints];
        ems::drv::sensors_get_ntc_curves(clt, iat);
        std::memcpy(g_page13_sensorcal, clt, sizeof(clt));
        std::memcpy(g_page13_sensorcal + sizeof(clt), iat, sizeof(iat));
        ems::drv::PressureCal fuel{}, oil{};
        ems::drv::sensors_get_pressure_cal(fuel, oil);
        std::memset(g_page13_sensorcal + kSensorCalPressOff, 0, kSensorCalPageBytes - kSensorCalPressOff);
        std::memcpy(g_page13_sensorcal + kSensorCalPressOff, &fuel, sizeof(fuel));
        std::memcpy(g_page13_sensorcal + kSensorCalPressOff + sizeof(fuel), &oil, sizeof(oil));
        std::memcpy(g_page13_sensorcal + kSensorCalNominalOff,
                    &ems::engine::fuel_press_nominal_bar_x1000, 2u);
    } else if (page == 0x0Cu) {
        // Read-only: snapshot do acumulador LTFT (hits + mean STFT).
        ems::engine::fuel_ltft_accum_export(
            g_page12_ltft_accum, static_cast<uint16_t>(sizeof(g_page12_ltft_accum)));
    }
}

// Escalares aplicados direto de uma escrita de página (TunerStudio) ou carregados da flash não
// têm outra validação: limita aos domínios físicos para que um valor ruim não vá a um motor
// rodando. Idempotente. Devolve true se alterou algo (o buffer de UI precisa ser refeito).
// Chamada ao fim de sync_table_from_page e no fim de nvm_boot_load_tables.
bool sensor_cal_apply_pressure(const uint8_t* page) noexcept {
    ems::drv::PressureCal fuel{}, oil{};
    uint16_t nominal = 0u;
    std::memcpy(&fuel, page + kSensorCalPressOff, sizeof(fuel));
    std::memcpy(&oil, page + kSensorCalPressOff + sizeof(fuel), sizeof(oil));
    std::memcpy(&nominal, page + kSensorCalNominalOff, 2u);
    if (nominal != 0u && (nominal < 500u || nominal > 20000u)) { return false; }
    if (!ems::drv::sensors_set_pressure_cal(fuel, oil)) { return false; }
    ems::engine::fuel_press_nominal_bar_x1000 = nominal;
    return true;
}

bool sanitize_applied_calibration() noexcept {
    namespace en = ems::engine;
    bool changed = false;
    auto cap = [&changed](auto& v, auto limit) {
        if (v > static_cast<std::remove_reference_t<decltype(v)>>(limit)) {
            v = static_cast<std::remove_reference_t<decltype(v)>>(limit);
            changed = true;
        }
    };
    cap(en::inj_duty_max_pct, 100u);                 // 0 = desligado
    cap(en::etb_idle_max_opening_x10, 1000u);
    if (en::etb_idle_min_opening_x10 > en::etb_idle_max_opening_x10) {
        en::etb_idle_min_opening_x10 = en::etb_idle_max_opening_x10;
        changed = true;
    }
    cap(en::decel_cut_ramp_ms, 5000u);
    for (auto& d : en::dwell_ms_x10_table) { cap(d, 100u); }      // ≤ 10 ms
    for (auto& f : en::dwell_rpm_factor_q8) { cap(f, 1024u); }    // ≤ 4,0×
    // Avanço base por célula (int8, graus): mesmo domínio do clamp final de ign_calc. Sem isto,
    // uma célula corrompida em +127° engole as correções de retardo (TC/launch/overrun).
    constexpr int8_t kSparkMinDeg = en::kAdvanceMinX10 / 10;
    constexpr int8_t kSparkMaxDeg = en::kAdvanceMaxX10 / 10;
    for (auto& row : en::spark_table) {
        for (auto& c : row) {
            if (c < kSparkMinDeg)      { c = kSparkMinDeg; changed = true; }
            else if (c > kSparkMaxDeg) { c = kSparkMaxDeg; changed = true; }
        }
    }
    // P2.3 (FUEL-9/NVM-5/6): tetos de plausibilidade nos domínios físicos que faltavam.
    // Correções multiplicativas ≤ 2× (x256: 512); dead-time ≤ 10 ms (como dwell).
    for (auto& c : en::clt_corr_x256) { cap(c, 512u); }
    for (auto& d : en::injector_dead_time_us) { cap(d, 10000u); }
    // X-tau: X ∈ [0,1] (Q8 ≤ 256), tau ≥ 1 ciclo (evita div0), eixo CLT monotónico.
    for (auto& x : en::xtau_x_fraction_q8) { cap(x, 256u); }
    for (auto& t : en::xtau_tau_cycles) { if (t == 0u) { t = 1u; changed = true; } }
    for (uint8_t i = 1u; i < en::kCorrectionTableSize; ++i) {
        if (en::xtau_clt_axis_x10[i] < en::xtau_clt_axis_x10[i - 1u]) {
            en::xtau_clt_axis_x10[i] = en::xtau_clt_axis_x10[i - 1u];
            changed = true;
        }
    }
    // VE por célula: piso 5% — 0 = sem combustível (lean/stall). Sem teto: a VE default
    // chega a 254% em carga alta (uint8, máx 255 é o limite natural); um teto de 200
    // cortava o tune legítimo. (P2.3)
    for (auto& row : en::ve_table) {
        for (auto& v : row) {
            if (v < 5u) { v = 5u; changed = true; }
        }
    }
    // Plausibilidade APP/ETB e limp-home: deltas e teto de abertura ≤ 100%.
    cap(en::app_max_delta_pct_x10, 1000u);
    cap(en::etb_max_delta_pct_x10, 1000u);
    cap(en::etb_max_open_pct_x10_limp, 1000u);
    // Shift de entrada DFCO ±1000 rpm (s16 cru aceitava ±3276,7 → corte ao ralenti).
    for (auto& d : en::decel_entry_delta_rpm_x10) {
        if (d > 1000)       { d = 1000;  changed = true; }
        else if (d < -1000) { d = -1000; changed = true; }
    }
    return changed;
}

// Aplica o buffer da página aos globals do engine. Retorna false se a página
// tiver validação própria e o conteúdo for rejeitado (buffer fica incoerente —
// caller deve restaurar com sync_page_from_table()).
bool sync_table_from_page(uint8_t page) noexcept {
    if (page == 0x00u) {
        // page0[0] reserved (IVC removed from wire); ignore host writes to that byte.
        g_page0[0] = 0u;
        // Aplica engine config (displacement, injector, AFR, trigger offset, etc.)
        // engine_config_load valida magic 0x4543 em bytes [14-15] — a escrita via
        // 'w' deve sempre incluir os 16 bytes completos com magic correcto.
        ems::engine::cfg::engine_config_load(g_page0, 16u);
        ems::engine::map_estimator_sync_engine_config();
        // Calibração de sensores (bytes 16-55) → globals + drivers
        ems::engine::apply_etb_calibration_from_page(g_page0 + 16, 40u);
        ems::engine::push_sensor_calibration_to_drivers();
        // Trims / CMP / anti-jerk / rev limit / ckp skip (56-76) — mesmo path do boot
        ems::engine::apply_page0_trims_driveability(g_page0, sizeof(g_page0));
        ems::engine::closed_loop_enable =
            (g_page0[80] != 0u) ? 1u : 0u;
        ems::engine::ltft_apply_burn_ve = (g_page0[81] != 0u) ? 1u : 0u;
        std::memcpy(&ems::engine::closed_loop_post_start_s, g_page0 + 82, 2u);
        std::memcpy(&ems::engine::ltft_adapt_min_rpm_x10,   g_page0 + 84, 2u);
        std::memcpy(&ems::engine::ltft_add_pw_threshold_us,   g_page0 + 86, 2u);
        std::memcpy(&ems::engine::decel_cut_tps_threshold_x10, g_page0 + 88, 2u);
        std::memcpy(&ems::engine::decel_cut_entry_rpm_x10,    g_page0 + 90, 4u);
        std::memcpy(&ems::engine::decel_cut_exit_rpm_x10,     g_page0 + 94, 4u);
        std::memcpy(&ems::engine::decel_cut_min_clt_x10,      g_page0 + 98, 2u);
        // Decel cut: entry must be ≥ exit (hysteresis). Swap if inverted.
        if (ems::engine::decel_cut_entry_rpm_x10 < ems::engine::decel_cut_exit_rpm_x10) {
            const uint32_t tmp = ems::engine::decel_cut_entry_rpm_x10;
            ems::engine::decel_cut_entry_rpm_x10 = ems::engine::decel_cut_exit_rpm_x10;
            ems::engine::decel_cut_exit_rpm_x10 = tmp;
        }
        if (ems::engine::decel_cut_tps_threshold_x10 > 200u) {
            ems::engine::decel_cut_tps_threshold_x10 = 200u;  // 20% max
        }
        // Marcha lenta ETB (bytes 100-105)
        std::memcpy(&ems::engine::etb_idle_rpm_target,      g_page0 + 100, 2u);
        std::memcpy(&ems::engine::etb_idle_min_opening_x10, g_page0 + 102, 2u);
        std::memcpy(&ems::engine::etb_idle_max_opening_x10, g_page0 + 104, 2u);
        // Idle RPM target vs CLT (bytes 106-121)
        std::memcpy(ems::engine::iac_clt_axis_x10,        g_page0 + 106, 16u);
        std::memcpy(ems::engine::iac_idle_target_rpm_x10, g_page0 + 122, 16u);
        std::memcpy(&ems::engine::wbo2_can_id,             g_page0 + 138, 2u);
        ems::app::can_stack_set_wbo2_rx_id(ems::engine::wbo2_can_id);
        std::memcpy(&ems::engine::stft_kp_x100,       g_page0 + 140, 2u);
        std::memcpy(&ems::engine::stft_ki_x1000,      g_page0 + 142, 2u);
        std::memcpy(&ems::engine::stft_clamp_pct_x10, g_page0 + 144, 2u);
        // STFT clamp as uint16 cast to int16 for PI — keep 1..500 (±0.1..50%).
        if (ems::engine::stft_clamp_pct_x10 == 0u) {
            ems::engine::stft_clamp_pct_x10 = 150u;  // default 15% (era 25%, 2026-08-14)
        } else if (ems::engine::stft_clamp_pct_x10 > 500u) {
            ems::engine::stft_clamp_pct_x10 = 500u;
        }
        if (ems::engine::stft_kp_x100 > 1000u) { ems::engine::stft_kp_x100 = 1000u; }
        if (ems::engine::stft_ki_x1000 > 1000u) { ems::engine::stft_ki_x1000 = 1000u; }
        std::memcpy(&ems::engine::xtau_x_min_q8,  g_page0 + 146, 2u);
        std::memcpy(&ems::engine::xtau_x_max_q8,  g_page0 + 148, 2u);
        std::memcpy(&ems::engine::xtau_tau_min,    g_page0 + 150, 2u);
        std::memcpy(&ems::engine::xtau_tau_max,    g_page0 + 152, 2u);
        std::memcpy(&ems::engine::ewg_kp_x10,       g_page0 + 154, 2u);
        std::memcpy(&ems::engine::ewg_ki_x10,       g_page0 + 156, 2u);
        std::memcpy(&ems::engine::ewg_kd_x10,       g_page0 + 158, 2u);
        std::memcpy(&ems::engine::ewg_pos_min_raw,  g_page0 + 160, 2u);
        std::memcpy(&ems::engine::ewg_pos_max_raw,  g_page0 + 162, 2u);
        // count=0 é válido: desliga multi-spark (calibration.h). Só valores >3
        // (corrupção/página antiga) são rejeitados.
        if (g_page0[172] <= 3u) {
            uint16_t ms_rpm = 0u;
            std::memcpy(&ms_rpm, g_page0 + 170, 2u);
            if (ms_rpm == 0u) {
                ms_rpm = ems::engine::kMsparkRpmCeilingX10;
            } else if (ms_rpm > ems::engine::kMsparkRpmCeilingX10) {
                ms_rpm = ems::engine::kMsparkRpmCeilingX10;  // hard max 1500 RPM
            }
            ems::engine::mspark_max_rpm_x10 = ms_rpm;
            ems::engine::mspark_count = g_page0[172];
            // % do dwell normal. Página antiga guarda ms×10 (ex.: 18): fora da faixa,
            // mantém o padrão em vez de ler como 18 %.
            uint16_t ms_pct = 0u;
            std::memcpy(&ms_pct, g_page0 + 173, 2u);
            if (ms_pct >= ems::engine::kMsparkDwellPctMin &&
                ms_pct <= ems::engine::kMsparkDwellPctMax) {
                ems::engine::mspark_dwell_pct = ms_pct;
            }
        }
        // LTFT authority (176-184): só layout v3+
        if (g_page0[ems::engine::kCalLayoutVersionOffset] ==
            ems::engine::kCalLayoutVersion) {
            uint16_t mult_c = 0u, add_c = 0u, max_s = 0u;
            std::memcpy(&mult_c, g_page0 + 176, 2u);
            std::memcpy(&add_c,  g_page0 + 178, 2u);
            std::memcpy(&max_s,  g_page0 + 182, 2u);
            if (mult_c != 0u) { ems::engine::ltft_mult_clamp_pct_x10 = mult_c; }
            if (add_c  != 0u) { ems::engine::ltft_add_clamp_us = add_c; }
            if (g_page0[180] != 0u) { ems::engine::ltft_learn_div = g_page0[180]; }
            if (g_page0[181] != 0u) { ems::engine::ltft_commit_gain_pct = g_page0[181]; }
            ems::engine::ltft_max_step_x10 = max_s;  // 0 = sem cap (válido)
            if (g_page0[184] <= 1u) {
                ems::engine::ltft_adapt_enable = g_page0[184];
            }
            {
                uint16_t hits = 0u;
                std::memcpy(&hits, g_page0 + 185, 2u);
                if (hits != 0u) {
                    ems::engine::ltft_learn_ready_hits = hits;
                }
                if (g_page0[187] != 0u) {
                    ems::engine::ltft_learn_max_err_x1000 = g_page0[187];
                }
                if (g_page0[188] != 0u) {
                    ems::engine::ltft_learn_ready_max_mean_err = g_page0[188];
                }
                if (g_page0[189] != 0u) {
                    ems::engine::ltft_learn_ready_min_stft_x10 = g_page0[189];
                }
                if (g_page0[190] != 0u) {
                    ems::engine::ltft_learn_ready_max_stft_x10 = g_page0[190];
                }
            }
            // Launch + TC (191-215): only layout v5+ — older blobs are zeros/garbage.
            ems::engine::launch_tc_apply_from_page0(g_page0, sizeof(g_page0));
            // CAN RX map 216-251 (id=0 disables each signal — safe on blank flash)
            ems::app::can_rx_map_apply_from_page0(g_page0, sizeof(g_page0));
            // MAP janela angular (264-269; was 246-251, overlapping the 3rd CAN
            // signal). Blob antigo = zeros → fica off e len mantém o default.
            ems::engine::map_window_enable = (g_page0[kPage0MapWindowOff + 0u] != 0u) ? 1u : 0u;
            // use_for_fuel: gate separado — ver AVISO de calibração em
            // map_window.h antes de ligar num motor real.
            ems::engine::map_window_use_for_fuel = (g_page0[kPage0MapWindowOff + 1u] != 0u) ? 1u : 0u;
            std::memcpy(&ems::engine::map_window_open_deg, g_page0 + kPage0MapWindowOff + 2u, 2u);
            // Deslocamento sobre o TDC de admissão (0-179°): uma tune antiga (ângulo absoluto 0-719°) é
            // reduzida módulo 180 em vez de mudar de cilindro; reler e regravar a calibração.
            ems::engine::map_window_open_deg = static_cast<uint16_t>(
                ems::engine::map_window_open_deg % 180u);
            uint16_t wlen = 0u;
            std::memcpy(&wlen, g_page0 + kPage0MapWindowOff + 4u, 2u);
            if (wlen != 0u) {
                ems::engine::map_window_len_deg =
                    (wlen < 10u) ? 10u : (wlen > 180u) ? 180u : wlen;
            }
            // Duty INJ + gates DFCO + knock morto (252-257)
            ems::engine::inj_duty_max_pct = g_page0[252];
            if (g_page0[253] != 0u) {
                ems::engine::inj_duty_tol_ms10 = g_page0[253];
            }
            std::memcpy(&ems::engine::decel_cut_map_max_bar_x100,
                        g_page0 + 254, 2u);
            ems::engine::decel_cut_gear_inhibit_ms10 = g_page0[256];
            ems::engine::knock_dead_min_p2p = g_page0[257];
        }
        // Polaridade TIM5 (page0[258]) — fora do gate de layout: blob antigo = 0
        // = subida (default).
        ems::engine::apply_page0_capture_polarity(g_page0, sizeof(g_page0));
        ems::engine::apply_page0_timing(g_page0, sizeof(g_page0), false);
        ems::engine::misfire_rebuild_map();   // janela de potência segue o offset do gatilho
        ems::engine::driveability_apply_page0(g_page0, sizeof(g_page0));
        // DFCO ramp-in ms (259-260); blob antigo = 0 = off.
        if (sizeof(g_page0) > (ems::engine::kDecelCutRampMsPage0Off + 1u)) {
            std::memcpy(&ems::engine::decel_cut_ramp_ms,
                        g_page0 + ems::engine::kDecelCutRampMsPage0Off, 2u);
        }
        etb_apply_idle_calibration();
    } else if (page == 0x01u) {
        std::memcpy(ems::engine::ve_table, g_page1_ve, sizeof(g_page1_ve));
    } else if (page == 0x02u) {
        std::memcpy(ems::engine::spark_table, g_page2_spark, sizeof(g_page2_spark));
    } else if (page == 0x04u) {
        std::memcpy(ems::engine::lambda_target_table_x1000, g_page4_lambda, sizeof(g_page4_lambda));
    } else if (page == 0x05u) {
        const uint8_t* p = g_page5_corr;
        std::memcpy(ems::engine::clt_corr_axis_x10,          p +   0, 16u);
        std::memcpy(ems::engine::clt_corr_x256,              p +  16, 16u);
        std::memcpy(ems::engine::iat_corr_axis_x10,          p +  32, 16u);
        std::memcpy(ems::engine::iat_corr_x256,              p +  48, 16u);
        std::memcpy(ems::engine::vbatt_corr_axis_mv,         p +  96, 16u);
        std::memcpy(ems::engine::injector_dead_time_us,      p + 112, 16u);
        std::memcpy(ems::engine::ae_clt_corr_axis_x10,       p + 128, 16u);
        std::memcpy(ems::engine::ae_clt_sens,                p + 144, 16u);
        std::memcpy(ems::engine::dwell_vbatt_axis_mv,        p + 160, 16u);
        std::memcpy(ems::engine::dwell_ms_x10_table,         p + 176, 16u);
        std::memcpy(ems::engine::lambda_delay_rpm_axis_x10,  p + 192, 12u);
        std::memcpy(ems::engine::lambda_delay_load_axis_bar_x100, p + 204, 12u);
        std::memcpy(ems::engine::lambda_delay_ms_table,      p + 216, 18u);
        std::memcpy(&ems::engine::ae_tpsdot_threshold_x10, p + 234, 2u);
        {
            uint16_t taper_raw = 0u;
            std::memcpy(&taper_raw, p + 236, 2u);
            ems::engine::fuel_ae_apply_taper_raw(taper_raw);
        }
        std::memcpy(&ems::engine::ae_max_pw_us,            p + 238, 2u);
        std::memcpy(&ems::engine::idle_spark_tps_max_x10,             p + 240, 2u);
        std::memcpy(&ems::engine::idle_spark_map_max_bar_x100,             p + 242, 2u);
        std::memcpy(&ems::engine::idle_spark_rpm_min_x10,             p + 244, 2u);
        std::memcpy(&ems::engine::idle_spark_window_above_target_x10, p + 246, 2u);
        std::memcpy(&ems::engine::idle_spark_deadband_rpm_x10,        p + 248, 2u);
        std::memcpy(&ems::engine::idle_spark_rpm_per_deg_x10,         p + 250, 2u);
        std::memcpy(&ems::engine::idle_spark_retard_limit_deg,        p + 252, 2u);
        std::memcpy(&ems::engine::idle_spark_advance_limit_deg,       p + 254, 2u);
    } else if (page == 0x06u) {
        const uint8_t* p = g_page6_xtau;
        std::memcpy(ems::engine::xtau_clt_axis_x10,  p +  0, 16u);
        std::memcpy(ems::engine::xtau_x_fraction_q8, p + 16, 16u);
        std::memcpy(ems::engine::xtau_tau_cycles,    p + 32, 16u);
        std::memcpy(ems::engine::ae_tpsdot_axis_x10, p + 48,  8u);
        std::memcpy(ems::engine::ae_pw_adder_us,     p + 56,  8u);
        std::memcpy(&ems::engine::crank_enter_rpm_x10,   p + 64, 2u);
        std::memcpy(&ems::engine::crank_exit_rpm_x10,    p + 66, 2u);
        std::memcpy(&ems::engine::crank_spark_deg,       p + 68, 2u);
        // SEG-6: sanitize no apply, igual ao boot (caminho de crank sem clamp do módulo).
        if (ems::engine::crank_spark_deg < ems::engine::kCrankSparkMinDeg) {
            ems::engine::crank_spark_deg = ems::engine::kCrankSparkMinDeg;
        }
        if (ems::engine::crank_spark_deg > ems::engine::kCrankSparkMaxDeg) {
            ems::engine::crank_spark_deg = ems::engine::kCrankSparkMaxDeg;
        }
        std::memcpy(&ems::engine::crank_min_pw_us,       p + 70, 2u);
        std::memcpy(&ems::engine::crank_prime_tooth,     p + 72, 2u);
        std::memcpy(&ems::engine::crank_prime_max_pw_us, p + 74, 2u);
        std::memcpy(&ems::engine::inj_small_pulse_break_us, p + 76, 2u);
        ems::engine::inj_small_pulse_rate_q8 = p[78];
        std::memcpy(ems::engine::eoi_rpm_axis_x10, p + 79, 12u);
        std::memcpy(ems::engine::eoi_clt_axis_x10, p + 91, 6u);
        std::memcpy(ems::engine::eoi_table_deg,    p + 97, 18u);
    } else if (page == 0x07u) {
        const uint8_t* p = g_page7_dwell2d;
        std::memcpy(ems::engine::dwell_rpm_axis_rpm,  p + 0,  8u);
        std::memcpy(ems::engine::dwell_rpm_factor_q8, p + 8,  8u);
        std::memcpy(&ems::engine::spark_skip_window_rpm_x10, p + 16, 2u);
        ems::engine::spark_skip_max_q8 = p[18];
    } else if (page == 0x08u) {
        // SEG-5: mesmos invariantes do boot — monotónico por modo, [0]=0, [9]=1000.
        // Rejeição com restauro do buffer para o 'r' não servir dados incoerentes.
        uint16_t map[4][10] = {};
        std::memcpy(map, g_page8_pedalmap, sizeof(map));
        if (!ems::engine::pedal_map_sanitize(map)) {
            std::memcpy(g_page8_pedalmap, ems::engine::etb_pedal_map, sizeof(g_page8_pedalmap));
            return false;
        }
        std::memcpy(ems::engine::etb_pedal_map, map, sizeof(map));
    } else if (page == 0x09u) {
        std::memcpy(ems::engine::boost_target_bar_x1000, g_page9_boost, sizeof(g_page9_boost));
        // SEG-1: teto são por célula (3.0 bar abs). Alvo absurdo gravado não pode
        // dar a volta nas comparações de uint16. O teto por célula (3.0 bar) é independente do
        // backstop de MAP (kBoostCutMapBarX100): alvo acima do backstop é cortado por ele.
        for (auto& row : ems::engine::boost_target_bar_x1000) {
            for (auto& v : row) {
                if (v > ems::engine::kBoostTargetMaxBarX1000) {
                    v = ems::engine::kBoostTargetMaxBarX1000;
                }
            }
        }
    } else if (page == 0x0Du) {
        int16_t clt[ems::drv::kNtcCurvePoints];
        int16_t iat[ems::drv::kNtcCurvePoints];
        std::memcpy(clt, g_page13_sensorcal, sizeof(clt));
        std::memcpy(iat, g_page13_sensorcal + sizeof(clt), sizeof(iat));
        // Tudo ou nada: valida e aplica a pressão primeiro; se as curvas forem rejeitadas, desfaz.
        ems::drv::PressureCal old_fuel{}, old_oil{};
        ems::drv::sensors_get_pressure_cal(old_fuel, old_oil);
        const uint16_t old_nominal = ems::engine::fuel_press_nominal_bar_x1000;
        if (!sensor_cal_apply_pressure(g_page13_sensorcal)) { return false; }
        if (!ems::drv::sensors_set_ntc_curves(clt, iat)) {
            (void)ems::drv::sensors_set_pressure_cal(old_fuel, old_oil);
            ems::engine::fuel_press_nominal_bar_x1000 = old_nominal;
            return false;
        }
        return true;
    } else if (page == 0x0Bu) {
        uint16_t rpm[ems::engine::kTableAxisSize];
        uint16_t load[ems::engine::kTableAxisSize];
        constexpr uint16_t kAxisBytes = 2u * ems::engine::kTableAxisSize;
        std::memcpy(rpm,  g_page11_axes + 0,          kAxisBytes);
        std::memcpy(load, g_page11_axes + kAxisBytes, kAxisBytes);
        return ems::engine::table_axes_set(rpm, load);
    }
    if (sanitize_applied_calibration()) {
        sync_page_from_table(page);   // o buffer de UI não pode ficar com o valor fora do limite
    }
    return true;
}

uint16_t editable_page_bit(uint8_t page) noexcept {
    if (page == 0x01u) { return 0x01u; }
    if (page == 0x02u) { return 0x02u; }
    if (page == 0x04u) { return 0x04u; }
    if (page == 0x05u) { return 0x08u; }
    if (page == 0x06u) { return 0x10u; }
    if (page == 0x07u) { return 0x20u; }
    if (page == 0x08u) { return 0x40u; }
    if (page == 0x09u) { return 0x80u; }
    if (page == 0x0Bu) { return 0x100u; }
    return 0u;
}

void mark_page_dirty(uint8_t page) noexcept {
    g_dirty_page_mask = static_cast<uint16_t>(g_dirty_page_mask | editable_page_bit(page));
}

void clear_page_dirty(uint8_t page) noexcept {
    g_dirty_page_mask = static_cast<uint16_t>(g_dirty_page_mask & static_cast<uint16_t>(~editable_page_bit(page)));
}

namespace {
bool burn_one_page(uint8_t page) noexcept {
    // Reavalia o gate antes de CADA página: um burn pode gravar a página pedida + page 0.
    if (!burn_rpm_safe()) { return false; }
    // O buffer de UI pode estar velho (VE com bake 'Y', autocal do ETB...): grava o estado vivo
    // das tabelas, não uma cópia antiga. Páginas 0 e 0x0B já se ressincronizam abaixo.
    if (page == 0x01u || page == 0x02u || (page >= 0x04u && page <= 0x09u)) {
        sync_page_from_table(page);
    }
    if (page == 0x00u) {
        // Serializa g_eng_cfg → g_page0[2-15] e guarda o slot NVM 0 completo.
        ems::engine::cfg::engine_config_serialize(g_page0, 16u);
        g_page0[ems::engine::kCalLayoutVersionOffset] = ems::engine::kCalLayoutVersion;
        const bool ok = ems::hal::nvm_save_calibration(0u, g_page0,
                                            static_cast<uint16_t>(sizeof(g_page0)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x01u) {
        const bool ok = ems::hal::nvm_save_calibration(1u, g_page1_ve, static_cast<uint16_t>(sizeof(g_page1_ve)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x02u) {
        const bool ok = ems::hal::nvm_save_calibration(2u, g_page2_spark, static_cast<uint16_t>(sizeof(g_page2_spark)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x04u) {
        const bool ok = ems::hal::nvm_save_calibration(3u, g_page4_lambda, sizeof(g_page4_lambda));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x05u) {
        const bool ok = ems::hal::nvm_save_calibration(4u, g_page5_corr, static_cast<uint16_t>(sizeof(g_page5_corr)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x06u) {
        const bool ok = ems::hal::nvm_save_calibration(5u, g_page6_xtau, static_cast<uint16_t>(sizeof(g_page6_xtau)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x07u) {
        const bool ok = ems::hal::nvm_save_calibration(6u, g_page7_dwell2d, static_cast<uint16_t>(sizeof(g_page7_dwell2d)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x08u) {
        const bool ok = ems::hal::nvm_save_calibration(7u, g_page8_pedalmap, static_cast<uint16_t>(sizeof(g_page8_pedalmap)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x09u) {
        const bool ok = ems::hal::nvm_save_calibration(8u, g_page9_boost, static_cast<uint16_t>(sizeof(g_page9_boost)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x0Du) {
        // Grava o que o firmware usa agora (o buffer pode estar velho ou nunca ter sido escrito).
        sync_page_from_table(0x0Du);
        const bool ok = ems::hal::nvm_save_calibration(10u, g_page13_sensorcal, static_cast<uint16_t>(sizeof(g_page13_sensorcal)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    if (page == 0x0Bu) {
        sync_page_from_table(0x0Bu);  // serializa eixos atuais → buffer
        const bool ok = ems::hal::nvm_save_calibration(9u, g_page11_axes, static_cast<uint16_t>(sizeof(g_page11_axes)));
        if (!ok) { return false; }
        clear_page_dirty(page);
        return true;
    }
    return false;
}
}  // namespace

// Table pages only load at boot when page 0 in flash carries the current
// layout version. Burning a table on a board whose page 0 was never burned
// (or holds an older layout) would be lost at the next power-up, so the first
// table burn also burns page 0 with its live values.
bool burn_page_to_flash(uint8_t page) noexcept {
    if (!burn_one_page(page)) { return false; }
    if (page == 0x00u) { return true; }
    uint8_t stored[ems::engine::kCalLayoutVersionOffset + 1u] = {};
    ems::hal::nvm_load_calibration(0u, stored, static_cast<uint16_t>(sizeof(stored)));
    if (stored[ems::engine::kCalLayoutVersionOffset] == ems::engine::kCalLayoutVersion) {
        return true;
    }
    sync_page_from_table(0x00u);
    return burn_one_page(0x00u);
}

void handle_read_done() noexcept {
    if (!command_bounds_ok()) {
        tx_push(kAckErr);
        reset_parser();
        return;
    }

    if (g_cmd_page == 0x03u) {
        update_realtime_page();
    } else {
        sync_page_from_table(g_cmd_page);
    }

    const uint8_t* ptr = page_ptr(g_cmd_page);
    if (ptr == nullptr) { tx_push(kAckErr); reset_parser(); return; }
    tx_push_bytes(ptr + g_cmd_off, g_cmd_len);
    reset_parser();
}

void handle_write_done() noexcept {
    if (!command_bounds_ok() || page_is_fw_owned(g_cmd_page)) {
        tx_push(kAckErr);
        reset_parser();
        return;
    }

    if (!sync_table_from_page(g_cmd_page)) {
        // Conteúdo rejeitado (ex.: eixos não monotónicos) — restaura o buffer
        // a partir dos globals para não servir dados incoerentes num 'r'.
        sync_page_from_table(g_cmd_page);
        tx_push(kAckErr);
        reset_parser();
        return;
    }
    mark_page_dirty(g_cmd_page);
    if (!g_write_ram_only) {
        if (!burn_rpm_safe() || !burn_page_to_flash(g_cmd_page)) {
            tx_push(kAckErr);
            reset_parser();
            return;
        }
    }
    tx_push(kAckOk);
    reset_parser();
}


}  // namespace ems::app::ui_detail
