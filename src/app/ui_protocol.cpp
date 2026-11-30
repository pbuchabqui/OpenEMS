#include "app/ui_protocol.h"
#include "app/ui_protocol_internal.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "app/can_stack.h"
#include "app/datalog.h"
#include "app/can_rx_map.h"
#include "hal/adc.h"
#include "hal/critical_section.h"
#include "hal/flex_fuel.h"
#include "hal/flash.h"
#include "hal/system.h"
#include "drv/ckp.h"
#include "drv/sensors.h"
#include "engine/calibration.h"
#include "engine/ecu_sched.h"
#include "engine/etb_control.h"
#include "engine/fuel_calc.h"
#include "engine/torque_manager.h"
#include "engine/map_estimator.h"
#include "app/status_bits.h"
#include "engine/ign_calc.h"
#include "engine/math_utils.h"
#include "engine/output_test.h"
#include "hal/timer.h"
#include "engine/constants.h"
#include "engine/table3d.h"
#include "hal/crc32.h"
#include "hal/system.h"
#include "hal/flash.h"
#include "engine/engine_config.h"
#include "engine/map_window.h"
#include "engine/cut_reason.h"

// DIAG rev-limit (definidos em main_stm32.cpp, escopo global) — dump 'D' [41..43].
extern uint32_t g_dbg_rev_limit_trips;
extern uint32_t g_dbg_rev_limit_rpm_x10;
extern uint32_t g_dbg_rev_limit_rpm_max;

namespace ems::app::ui_detail {

// 'D' [46-49]: hi16 = média do slot (bar×1000), lo16 = balance ×1000 (int16
// reinterpretado como u16 — o dash reconverte com sinal).
static inline uint32_t map_window_diag_word(uint8_t slot) noexcept {
    const uint16_t bal = static_cast<uint16_t>(
        ems::engine::map_window_balance_x1000(slot));
    return (static_cast<uint32_t>(ems::engine::map_window_slot_bar_x1000(slot)) << 16) |
           bal;
}

// Timeout entre bytes de um comando em andamento: sem ele um byte solto que abre um envelope
// (ou um comando com argumentos) engolia os comandos seguintes até chegar byte suficiente, e
// nunca ressincronizava. Passado o prazo o parser volta a IDLE.
static constexpr uint32_t kParseByteTimeoutMs = 250u;
static uint32_t g_parse_last_byte_ms = 0u;

// Interlock de 'Y' (grava a VE) e 'Z' (zera o aprendizado): o primeiro byte só arma e
// responde kAckArmed; o mesmo comando em até kDestructiveArmMs executa. Um byte solto ou
// ruído no fio não consegue disparar nenhum dos dois.
static constexpr uint32_t kDestructiveArmMs = 5000u;
static uint8_t  g_armed_cmd = 0u;
static uint32_t g_armed_ms = 0u;

static bool destructive_cmd_confirmed(uint8_t cmd) noexcept {
    const uint32_t now = millis();
    if (g_armed_cmd == cmd && (now - g_armed_ms) <= kDestructiveArmMs) {
        g_armed_cmd = 0u;
        return true;
    }
    g_armed_cmd = cmd;
    g_armed_ms = now;
    return false;
}

void parse_byte(uint8_t b) noexcept {
    {
        const uint32_t now = millis();
        if (g_state != ParseState::IDLE && (now - g_parse_last_byte_ms) > kParseByteTimeoutMs) {
            reset_parser();
        }
        g_parse_last_byte_ms = now;
    }
    if (g_state == ParseState::IDLE) {
        // Ignore line-state reset probe bytes used by some host stacks.
        if (b == 0xF0u) {
            return;
        }
        // Auto-detect envelope TS: comandos legacy são ASCII ≥ 0x20; um frame
        // envelope começa pelo byte alto do size BE (0x00-0x01 para ≤ 263 B).
        // O size BE de um payload ≤ kEnvMaxPayload (807) tem byte alto 0x00-0x03; CR/LF e outros
        // controles soltos (terminais) não iniciam envelope.
        if (b <= 0x03u) {
            g_env_size = static_cast<uint16_t>(static_cast<uint16_t>(b) << 8u);
            g_state = ParseState::ENV_SIZE_LO;
            return;
        }
        if (b == static_cast<uint8_t>('Q')) {
            tx_push_bytes(reinterpret_cast<const uint8_t*>(kSignature), static_cast<uint16_t>(sizeof(kSignature) - 1u));
            return;
        }
        if (b == static_cast<uint8_t>('H')) {
            tx_push_bytes(reinterpret_cast<const uint8_t*>(kSignature), static_cast<uint16_t>(sizeof(kSignature) - 1u));
            return;
        }
        if (b == static_cast<uint8_t>('S')) {
            tx_push_bytes(reinterpret_cast<const uint8_t*>(kFwVersion), static_cast<uint16_t>(sizeof(kFwVersion) - 1u));
            return;
        }
        if (b == static_cast<uint8_t>('i')) {
            // DBGMCU_IDCODE (4 bytes LE): confirma a revisão do silício (REV_ID = bits 31:16) sem sonda.
            const uint32_t id = chip_idcode();
            for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(id >> (8u * i))); }
            return;
        }
        if (b == static_cast<uint8_t>('j')) {
            // Resultado da operação sacrificial do boot (errata ES0565 §2.2.33), 14 bytes:
            // ran, first_kind, status, reserved, first_us(u32 LE), second_us(u32 LE), slot(u16 LE).
            const ems::hal::NvmBootOpDiag d = ems::hal::nvm_boot_first_op_diag();
            tx_push(d.ran); tx_push(d.first_kind); tx_push(d.status); tx_push(d.reserved);
            for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(d.first_us >> (8u * i))); }
            for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(d.second_us >> (8u * i))); }
            tx_push(static_cast<uint8_t>(d.slot)); tx_push(static_cast<uint8_t>(d.slot >> 8u));
            return;
        }
        if (b == static_cast<uint8_t>('k')) {
            // Latência da ISR do CKP + ICACHE (diagnóstico de bancada, só leitura), 41 bytes, tudo u32 LE
            // exceto o byte 24: tooth_max, tooth_last, gap_max, gap_last (ticks do TIM5, 62,5 MHz = 16 ns),
            // icache_hits, icache_misses (monitores do ICACHE; miss é de 16 bit), icache_on (u8, byte 24),
            // e a partir do byte 25 o custo das partes do gap: rebuild_max, rebuild_last, arm0_max, arm0_last.
            const ems::drv::CkpIsrDiag d = ems::drv::ckp_isr_diag();
            uint32_t gap[4];
            ::ecu_sched_gap_diag(gap);
            const uint32_t words[6] = {d.tooth_max, d.tooth_last, d.gap_max, d.gap_last,
                                       icache_hits(), icache_misses()};
            for (uint8_t w = 0u; w < 6u; ++w) {
                for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(words[w] >> (8u * i))); }
            }
            tx_push(icache_is_enabled() ? 1u : 0u);
            for (uint8_t w = 0u; w < 4u; ++w) {
                for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(gap[w] >> (8u * i))); }
            }
            return;
        }
        if (b == static_cast<uint8_t>('p')) {
            // Perfil das seções críticas (diagnóstico de bancada, só leitura), 25 bytes: enabled (u8, 1 = firmware
            // compilado com -DEMS_CS_PROF=1; senão tudo zero) e, para o balde 0 (laço principal) e o 1 (SysTick e
            // demais exceções, sem a ISR do TIM5): max_cycles, max_pc, count (u32 LE; ciclos do DWT a 250 MHz).
            tx_push(ems::hal::cs_prof_enabled() ? 1u : 0u);
            for (uint8_t bk = 0u; bk < 2u; ++bk) {
                const uint32_t words[3] = {ems::hal::g_cs_prof_max_cycles[bk], ems::hal::g_cs_prof_max_pc[bk],
                                           ems::hal::g_cs_prof_count[bk]};
                for (uint8_t w = 0u; w < 3u; ++w) {
                    for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(words[w] >> (8u * i))); }
                }
            }
            return;
        }
        if (b == static_cast<uint8_t>('o')) {
            // Saídas por output compare de hardware (diagnóstico de bancada, só leitura), 129 bytes:
            // enabled_mask (u8, bit por ECU_CH_*: 1 = canal no comparador, 0 = BSRR) e, para os 8 canais na
            // ordem ECU_CH_*, armed[8], miss[8], skip[8], orphan[8] (u32 LE). 'l' zera os contadores.
            EcuSchedOcDiag d{};
            ::ecu_sched_oc_diag(&d);
            tx_push(d.enabled_mask);
            const uint32_t* groups[4] = {d.armed, d.miss, d.skip, d.orphan};
            for (uint8_t g = 0u; g < 4u; ++g) {
                for (uint8_t ch = 0u; ch < 8u; ++ch) {
                    for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(groups[g][ch] >> (8u * i))); }
                }
            }
            return;
        }
        if (b == static_cast<uint8_t>('m')) {
            // ADC bruto dos 8 canais primários (diagnóstico de bancada, só leitura), 16 bytes, 8 x u16 LE na ordem de
            // AdcPrimaryChannel: MAP(PA3), MAF_V, TPS(PA4), KNOCK(PA5 no RGT6, PA7 no VGT6), APP1, APP2, ETB_TPS1, ETB_TPS2. Sem filtro,
            // sem calibração e sem limitador: serve para separar "o pino chega" de "a conversão em % erra".
            for (uint8_t ch = 0u; ch < 8u; ++ch) {
                const uint16_t raw = ems::hal::adc_primary_read(static_cast<ems::hal::AdcPrimaryChannel>(ch));
                tx_push(static_cast<uint8_t>(raw));
                tx_push(static_cast<uint8_t>(raw >> 8u));
            }
            return;
        }
        if (b == static_cast<uint8_t>('n')) {
            // Registradores que decidem se o pino chega ao ADC1 (só leitura), 32 bytes, 8 x u32 LE:
            // GPIOA_MODER, ADC1_DIFSEL, ADC1_SQR1, ADC1_SQR2, ADC1_SMPR1, ADC1_SMPR2, ADC1_CFGR1, ADC1_ISR.
            const ems::hal::AdcRegDiag r = ems::hal::adc_reg_diag();
            const uint32_t words[8] = {r.gpioa_moder, r.adc1_difsel, r.adc1_sqr1, r.adc1_sqr2,
                                       r.adc1_smpr1, r.adc1_smpr2, r.adc1_cfgr1, r.adc1_isr};
            for (uint8_t w = 0u; w < 8u; ++w) {
                for (uint8_t i = 0u; i < 4u; ++i) { tx_push(static_cast<uint8_t>(words[w] >> (8u * i))); }
            }
            return;
        }
        if (b == static_cast<uint8_t>('l')) {
            // Zera os máximos de 'k' e os monitores do ICACHE (que saturam, não dão a volta): medir em regime
            // depois da partida. Não toca em saída nem em calibração.
            ems::drv::ckp_isr_diag_reset();
            ::ecu_sched_gap_diag_reset();
            ::ecu_sched_oc_diag_reset();
            ems::hal::cs_prof_reset();
            icache_monitors_reset();
            tx_push(kAckOk);
            return;
        }
        if (b == static_cast<uint8_t>('F')) {
            tx_push_bytes(reinterpret_cast<const uint8_t*>(kProtocolVersion), static_cast<uint16_t>(sizeof(kProtocolVersion) - 1u));
            return;
        }
        if (b == static_cast<uint8_t>('C')) {
            tx_push(kAckOk);
            tx_push(kCommsTestMagic);
            return;
        }
        if (b == static_cast<uint8_t>('A')) {
            update_realtime_page();
            tx_push_bytes(g_page3_rt, sizeof(g_page3_rt));
            return;
        }
        if (b == static_cast<uint8_t>('O')) {
            update_realtime_page();
            tx_push_bytes(g_page3_rt, sizeof(g_page3_rt));
            return;
        }
        if (b == static_cast<uint8_t>('r')) {
            g_state = ParseState::READ_ARGS;
            g_arg_pos = 0u;
            g_cmd_page = 0u;
            g_cmd_off = 0u;
            g_cmd_len = 0u;
            return;
        }
        if (b == static_cast<uint8_t>('w')) {
            g_state = ParseState::WRITE_ARGS;
            g_arg_pos = 0u;
            g_cmd_page = 0u;
            g_cmd_off = 0u;
            g_cmd_len = 0u;
            g_write_pos = 0u;
            g_write_ram_only = false;
            return;
        }
        if (b == static_cast<uint8_t>('x')) {
            g_state = ParseState::WRITE_ARGS;
            g_arg_pos = 0u;
            g_cmd_page = 0u;
            g_cmd_off = 0u;
            g_cmd_len = 0u;
            g_write_pos = 0u;
            g_write_ram_only = true;
            return;
        }
        if (b == static_cast<uint8_t>('b')) {
            g_state = ParseState::BURN_ARGS;
            g_arg_pos = 0u;
            g_cmd_page = 0u;
            return;
        }
        if (b == static_cast<uint8_t>('d')) {
            // Legacy: só o byte baixo (páginas 1-9); página 11 (bit 8) é
            // reportada apenas no 'd' do envelope, que devolve os 16 bits.
            tx_push(static_cast<uint8_t>(g_dirty_page_mask & 0xFFu));
            return;
        }
        if (b == static_cast<uint8_t>('B')) {
            g_state = ParseState::BENCH_ARG;
            return;
        }
        if (b == static_cast<uint8_t>('L')) {
            // Datalog SD: 1 byte de argumento (bit0 = ligado, bits1-2 = taxa 0..3 =
            // 100/200/500/1000 Hz, bit7 = só consultar). Resposta: [ACK][estado do log][estado do SD]
            // [ligado | taxa<<1].
            g_state = ParseState::LOG_ARG;
            return;
        }
        if (b == static_cast<uint8_t>('Z')) {
            // LEARN session reset: STFT + accum + LTFT NVM-shadow (dirty) + dbg.
            // Não burn de page0/VE. Sector adaptativo pode flushar LTFT zeros.
            if (!destructive_cmd_confirmed(b)) {
                tx_push(kAckArmed);
                return;
            }
            ems::engine::fuel_reset_learn_session();
            tx_push(kAckOk);
            return;
        }
        if (b == static_cast<uint8_t>('Y')) {
            // Apply manual: bake-in de todas as células LEARN ready na VE (RAM).
            // Resposta: [ACK][n_commits u8] — n satura em 255.
            if (!destructive_cmd_confirmed(b)) {
                tx_push(kAckArmed);   // mantém os 2 bytes da resposta: [kAckArmed][0]
                tx_push(0u);
                return;
            }
            const uint16_t n = ems::engine::fuel_ltft_accum_apply_all_ready();
            tx_push(kAckOk);
            tx_push(static_cast<uint8_t>((n > 255u) ? 255u : n));
            return;
        }
        if (b == static_cast<uint8_t>('T')) {
            g_state = ParseState::TEST_ARGS;
            g_arg_pos = 0u;
            return;
        }
        if (b == static_cast<uint8_t>('K')) {
            // Osciloscópio CKP/CMP: [ckp_idx][cmp_idx][cmp_ref_tooth]
            // + 64×u32 LE (ring CKP) + 8×u32 LE (ring CMP)
            // + âncora angular: [tooth_index u8][phase_A u8][sync_state u8]
            //   do snapshot no instante do dump — a borda CKP mais recente
            //   corresponde a tooth_index (±1 dente), permitindo ao host
            //   propagar o ângulo 0-720° borda-a-borda. Total = 294 bytes.
            // Leitura dos rings sem critical section: u32 alinhado é atômico
            // no M33; tearing entre elementos é aceitável para visualização.
            tx_push(ems::drv::g_scope_ckp_idx);
            tx_push(ems::drv::g_scope_cmp_idx);
            tx_push(ems::drv::ckp_get_cmp_ref_tooth());
            uint8_t tmp[4];
            for (uint8_t i = 0u; i < 64u; ++i) {
                write_u32_le(tmp, ems::drv::g_scope_ckp_ts[i]);
                tx_push_bytes(tmp, 4u);
            }
            for (uint8_t i = 0u; i < 8u; ++i) {
                write_u32_le(tmp, ems::drv::g_scope_cmp_ts[i]);
                tx_push_bytes(tmp, 4u);
            }
            const ems::drv::CkpSnapshot snap = ems::drv::ckp_snapshot();
            tx_push(static_cast<uint8_t>(snap.tooth_index > 57u ? 57u
                                         : snap.tooth_index));
            tx_push(snap.phase_A ? 1u : 0u);
            tx_push(static_cast<uint8_t>(snap.state));
            return;
        }
        if (b == static_cast<uint8_t>('G')) {
            // Angle measurement via sched API (no raw symbol peeks).
            // Format: [gap_ts:4] [idx:1] [8×{ts:4, high:1, ch:1}] = 53 bytes
            uint32_t gap = 0U;
            uint8_t ridx = 0U;
            EcuSchedTsSample samples[8];
            ecu_sched_get_angle_trace(&gap, &ridx, samples);
            tx_push_bytes(reinterpret_cast<const uint8_t*>(&gap), 4U);
            tx_push(ridx);
            for (uint8_t i = 0; i < 8U; ++i) {
                tx_push_bytes(reinterpret_cast<const uint8_t*>(&samples[i].ts), 4U);
                tx_push(samples[i].high);
                tx_push(samples[i].channel);
            }
            return;
        }
        if (b == static_cast<uint8_t>('P')) {
            // Trava PW/dwell/avanço de bancada — só permitida em output-test
            // (que já exige motor parado para entrar) e com o motor
            // efetivamente parado agora; sem isto, o firmware real não tem
            // como destravar (ecu_sched_test_reset() é host-test-only) além
            // de power-cycle. Destrave automático em output_test restore_safe().
            const auto p_snap = ems::drv::ckp_snapshot();
            const bool ok = ems::engine::output_test_active() && (p_snap.rpm_x10 == 0u);
            if (ok) {
                ecu_sched_bench_pw_lock_next_commit();
                ecu_sched_commit_calibration_x10(100, 22500U, 50000U, 30U);  // eoi_lead=30° (EOI targeting, valor de bench)
            }
            tx_push(ok ? kAckOk : kAckErr);
            return;
        }
        if (b == static_cast<uint8_t>('V')) {
            uint32_t v[24];
            ecu_sched_get_pin_counts_u32x24(v);
            tx_push_bytes(reinterpret_cast<const uint8_t*>(v), 96U);
            return;
        }
        if (b == static_cast<uint8_t>('D')) {
            EcuSchedDiagSnapshot sd{};
            ecu_sched_get_diag_snapshot(&sd);
            // 52×u32 = 208 B (era 51; +1 razões de corte [51])
            const uint32_t diag[52] = {
                sd.late_event_count,
                sd.cycle_schedule_drop_count,
                sd.inj1_arm,
                sd.seq_calls,
                sd.evt_overflow,
                sd.clear_all_count,
                sd.presync_count,
                sd.dwell_watchdog_count,
                ems::drv::g_diag_isr_count,
                ems::drv::g_dbg_tc_gap,
                ems::drv::g_dbg_tc_spike,
                ems::drv::g_dbg_tc_normal,
                sd.phase_skip,
                sd.phase_fire,
                sd.evt_inserted,
                sd.evt_dispatched,
                sd.diag_presync_revs,
                sd.diag_seq_revs,
                sd.diag_clear_all_count,
                ems::drv::g_dbg_gap_accepted,
                ems::drv::g_dbg_gap_premature,
                ems::drv::g_dbg_gap_last_tc,
                ems::drv::g_dbg_loss_missing_gap,
                ems::drv::g_dbg_loss_stall,
                ems::drv::g_dbg_loss_avg,
                ems::drv::g_dbg_loss_delta,
                ems::engine::g_dbg_stft_blocked_clt,
                ems::engine::g_dbg_stft_blocked_o2,
                ems::engine::g_dbg_stft_blocked_ae,
                ems::engine::g_dbg_stft_blocked_cut,
                ems::engine::g_dbg_stft_runs,
                static_cast<uint32_t>(ems::engine::g_dbg_stft_last_err),
                static_cast<uint32_t>(ems::engine::g_stft_integrator_x1000),
                ems::engine::g_dbg_ltft_accum_accepted,
                ems::engine::g_dbg_ltft_accum_rejected,
                ems::engine::g_dbg_ltft_accum_commits,
                // flags: b8-15 burn_ve, b16 burn_pending (b0-7 pad reserved=0)
                (static_cast<uint32_t>(ems::engine::ltft_apply_burn_ve) << 8) |
                    (ems::engine::fuel_ltft_ve_burn_pending() ? (1u << 16) : 0u),
                // [37..40] discriminação dos gatilhos de perda de FULL_SYNC (0-based).
                // g_dbg_gap_premature já está em [20]; missing_gap (overrun) em [22].
                ems::drv::g_dbg_loss_histogram,  // [37] gate hist mx>1.5×mn
                ems::drv::g_dbg_loss_wrap,        // [38] tooth_index 57→0 sem gap
                ems::drv::g_dbg_loss_hist_mn,     // [39] min do último trip hist
                ems::drv::g_dbg_loss_hist_mx,     // [40] max do último trip hist
                // [41..43] rev-limit: trips (borda subida), rpm que disparou, pico global
                ::g_dbg_rev_limit_trips,     // [41]
                ::g_dbg_rev_limit_rpm_x10,   // [42] rpm_x10 no último trip
                ::g_dbg_rev_limit_rpm_max,   // [43] maior rpm_x10 já visto (glitch?)
                ems::drv::ckp_instant_rpm_x10(),  // [44] RPM×10 volta-a-volta (360°)
                ems::drv::g_dbg_skip_after_silence,  // [45] dentes descartados pós-silêncio
                // [46-49] MAP janela angular slot 0-3: hi16 = média bar×1000,
                // lo16 = balance ×1000 (int16 reinterpretado como u16).
                map_window_diag_word(0u),
                map_window_diag_word(1u),
                map_window_diag_word(2u),
                map_window_diag_word(3u),
                ems::engine::map_window_cycles(),    // [50] ciclos 720° completos
                // [51] razões de corte: hi16 = spark, lo16 = fuel (cut_reason.h)
                (static_cast<uint32_t>(ems::engine::g_spark_cut_reasons) << 16) |
                    ems::engine::g_fuel_cut_reasons,
            };
            tx_push_bytes(reinterpret_cast<const uint8_t*>(diag), sizeof(diag));
            return;
        }
        return;
    }

    if (g_state == ParseState::ENV_SIZE_LO) {
        g_env_size = static_cast<uint16_t>(g_env_size | b);
        if (g_env_size == 0u || g_env_size > kEnvMaxPayload) {
            reset_parser();
            return;
        }
        g_env_pos = 0u;
        g_state = ParseState::ENV_PAYLOAD;
        return;
    }

    if (g_state == ParseState::ENV_PAYLOAD) {
        g_env_buf[g_env_pos] = b;
        ++g_env_pos;
        if (g_env_pos >= g_env_size) {
            g_env_rx_crc = 0u;
            g_env_crc_pos = 0u;
            g_state = ParseState::ENV_CRC;
        }
        return;
    }

    if (g_state == ParseState::ENV_CRC) {
        g_env_rx_crc = (g_env_rx_crc << 8u) | b;
        ++g_env_crc_pos;
        if (g_env_crc_pos >= 4u) {
            if (ems::hal::crc32_calc(g_env_buf, g_env_size) == g_env_rx_crc) {
                env_dispatch(g_env_buf, g_env_size);
            } else {
                env_send_response(kTsRcCrcErr, nullptr, 0u);
            }
            reset_parser();
        }
        return;
    }

    if (g_state == ParseState::TEST_ARGS) {
        g_test_args[g_arg_pos] = b;
        ++g_arg_pos;
        if (g_arg_pos < 4u) { return; }
        handle_test_cmd();
        reset_parser();
        return;
    }

    if (g_state == ParseState::BENCH_ARG) {
        // Bench-mode CLT/IAT p/ HIL: 0=off (ADC normal), !=0=on (90°C/25°C fixos,
        // sem SENSOR_FAULT pelos canais CLT/IAT). Ver sensors_set_bench_clt_iat.
        // Ligar o bench (CLT/IAT/λ fixos que liberam o closed-loop) com o motor girando
        // mascararia sensores reais: só liga com o virabrequim parado; desligar é sempre livre.
        if (b != 0u && !burn_rpm_safe()) {
            tx_push(kAckErr);
            reset_parser();
            return;
        }
        ems::drv::sensors_set_bench_clt_iat(b != 0u, 900, 250);
        // Lambda simulado λ=1.000: liberta o closed-loop (STFT/LTFT) sem WBO2
        // físico — com λ medido fixo, o trim caminha até o alvo da tabela
        // (exercita integrador e aprendizagem; não converge, por design).
        ems::app::can_stack_set_bench_lambda(b != 0u, 1000u);
        tx_push(kAckOk);
        reset_parser();
        return;
    }

    if (g_state == ParseState::LOG_ARG) {
        if ((b & 0x80u) == 0u) {
            ems::app::datalog_set_rate_code(static_cast<uint8_t>((b >> 1u) & 0x03u));
            ems::app::datalog_set_enabled((b & 0x01u) != 0u);
        }
        const ems::app::DatalogStats dl = ems::app::datalog_stats();
        tx_push(kAckOk);
        tx_push(static_cast<uint8_t>(dl.state));
        tx_push(dl.sd_state);
        tx_push(static_cast<uint8_t>((dl.enabled ? 1u : 0u) | (dl.rate_code << 1u)));
        reset_parser();
        return;
    }

    if (g_state == ParseState::BURN_ARGS) {
        g_cmd_page = normalize_page_id(b);
        if (burn_rpm_safe() && burn_page_to_flash(g_cmd_page)) {
            tx_push(kAckOk);
        } else {
            tx_push(kAckErr);
        }
        reset_parser();
        return;
    }

    if (g_state == ParseState::READ_ARGS || g_state == ParseState::WRITE_ARGS) {
        switch (g_arg_pos) {
            case 0u:
                g_cmd_page = normalize_page_id(b);
                break;
            case 1u:
                g_cmd_off = b;
                break;
            case 2u:
                g_cmd_off = static_cast<uint16_t>(g_cmd_off | (static_cast<uint16_t>(b) << 8u));
                break;
            case 3u:
                g_cmd_len = b;
                break;
            case 4u:
                g_cmd_len = static_cast<uint16_t>(g_cmd_len | (static_cast<uint16_t>(b) << 8u));
                break;
            default:
                break;
        }
        ++g_arg_pos;

        if (g_arg_pos < 5u) {
            return;
        }

        if (g_state == ParseState::READ_ARGS) {
            handle_read_done();
            return;
        }

        if (!command_bounds_ok() || page_is_fw_owned(g_cmd_page)) {
            tx_push(kAckErr);
            reset_parser();
            return;
        }

        if (g_cmd_len == 0u) {
            tx_push(kAckOk);
            reset_parser();
            return;
        }

        // Buffer velho (estado vivo mudou por trás dele) seria aplicado inteiro: ressincroniza
        // com as tabelas antes de receber os bytes (ver env_try_write).
        sync_page_from_table(g_cmd_page);
        g_state = ParseState::WRITE_DATA;
        g_write_pos = 0u;
        return;
    }

    if (g_state == ParseState::WRITE_DATA) {
        uint8_t* ptr = page_ptr(g_cmd_page);
        // FIX-3: guarda defensiva — page_ptr() retorna nullptr para page inválida.
        // Em teoria g_cmd_page já foi validado em WRITE_ARGS, mas a guarda aqui
        // protege contra refatorações futuras que criem caminhos alternativos para
        // WRITE_DATA sem validação prévia.
        if (ptr == nullptr) {
            reset_parser();
            return;
        }
        ptr[g_cmd_off + g_write_pos] = b;
        ++g_write_pos;
        if (g_write_pos >= g_cmd_len) {
            handle_write_done();
        }
    }
}

void reset_pages() noexcept {
    // The whole page 0 mirrors the live values before any 'w': a partial
    // write (one TunerStudio field) applies the full buffer, so every byte
    // must already hold the current value, not zero.
    std::memset(g_page0, 0, sizeof(g_page0));
    sync_page_from_table(0x00u);
    std::memcpy(g_page1_ve,    ems::engine::ve_table,    sizeof(g_page1_ve));
    std::memcpy(g_page2_spark, ems::engine::spark_table, sizeof(g_page2_spark));
    std::memset(g_page3_rt, 0, sizeof(g_page3_rt));
    sync_page_from_table(0x04u);
    sync_page_from_table(0x05u);
    sync_page_from_table(0x06u);
    sync_page_from_table(0x07u);
    sync_page_from_table(0x0Bu);
    sync_page_from_table(0x0Du);
    g_dirty_page_mask = 0u;
}

}  // namespace ems::app::ui_detail

namespace ems::app {

using namespace ems::app::ui_detail;


void ui_boot_apply_page0(const uint8_t* page0, uint16_t len) noexcept {
    if (page0 == nullptr) { return; }
    const uint16_t n = (len < sizeof(g_page0)) ? len : static_cast<uint16_t>(sizeof(g_page0));
    std::memcpy(g_page0, page0, n);
    static_cast<void>(sync_table_from_page(0x00u));
    ems::engine::apply_page0_timing(g_page0, sizeof(g_page0), true);
}

void ui_init() noexcept {
    enter_critical();
    g_rx_head = 0u;
    g_rx_tail = 0u;
    g_rx_flag = false;
    g_tx_head = 0u;
    g_tx_tail = 0u;
    exit_critical();

    reset_pages();
    reset_parser();
    g_armed_cmd = 0u;
    ui_update_rt_metrics(0u, 0, 0);
    ui_update_rt_sched_diag(0u, 0u, 0u, 0, 0u);
}

void ui_rx_byte(uint8_t byte) noexcept {
    const uint16_t next = static_cast<uint16_t>((g_rx_head + 1u) & kRxMask);
    if (next != g_rx_tail) {
        g_rx_buf[g_rx_head] = byte;
        g_rx_head = next;
        g_rx_flag = true;
    }
}


void ui_process() noexcept {
    // Auto-learn: flush VE → flash se pedido e RPM seguro (nunca em alta rotação).
    // P3: backoff em caso de falha — antes re-tentava a cada passagem (~2 ms, erase+program
    // síncrono), desgastando a flash e carregando o loop. Após falha espera ~2 s.
    if (ems::engine::fuel_ltft_ve_burn_pending() &&
        ems::engine::ltft_apply_burn_ve != 0u &&
        burn_rpm_safe()) {
        static uint16_t s_retry_delay = 0u;
        if (s_retry_delay > 0u) {
            --s_retry_delay;
        } else {
            sync_page_from_table(0x01u);
            if (burn_page_to_flash(0x01u)) {
                ems::engine::fuel_ltft_ve_burn_clear();
            } else {
                s_retry_delay = 1000u;   // ~2 s a ~2 ms/passagem
            }
        }
    }

    if (!g_rx_flag && g_rx_head == g_rx_tail) {
        return;
    }

    uint8_t b = 0u;
    // COM-3: orçamento por passagem — uma rajada de comandos pesados ('A'/'O'/'D'/'K',
    // até ~96 bytes/pump) não estica o super-loop em ms (o slot de 2 ms de fuel/ign e o
    // ETB atrasavam pelo mesmo tempo). O resto fica no ring para o pump seguinte (2 ms).
    uint16_t budget = 64u;
    while (budget > 0u && rx_pop(b)) {
        parse_byte(b);
        --budget;
    }
}

bool ui_tx_pop(uint8_t& byte) noexcept {
    if (g_tx_head == g_tx_tail) {
        return false;
    }
    byte = g_tx_buf[g_tx_tail];
    g_tx_tail = static_cast<uint16_t>((g_tx_tail + 1u) & kTxMask);
    return true;
}

void ui_update_rt_metrics(uint8_t pw_ms_x10, int8_t advance_deg, int8_t stft_p100,
                          uint8_t lambda_target_d4, int8_t ltft_pct) noexcept {
    g_rt_pw_ms_x10  = pw_ms_x10;
    g_rt_advance_deg = advance_deg;
    g_rt_stft_p100  = stft_p100;
    g_rt_lambda_target_d4 = lambda_target_d4;
    g_rt_ltft_pct   = ltft_pct;
}

void ui_update_rt_sched_diag(uint32_t late_events,
                             uint32_t cycle_schedule_drop_count,
                             uint32_t calibration_clamp_count,
                             int16_t advance_x10,
                             uint8_t sync_state_raw) noexcept {
    g_rt_sched_late_events = late_events;
    g_rt_sched_cycle_schedule_drop_count = cycle_schedule_drop_count;
    g_rt_sched_calibration_clamp_count = calibration_clamp_count;
    g_rt_advance_x10 = advance_x10;
    g_rt_sync_state_raw = sync_state_raw;
}

void ui_set_rev_limit_active(bool active) noexcept {
    g_rt_rev_limit_active = active;
}

void ui_update_loop_diag(uint32_t loop2ms_last_us,
                         uint32_t loop2ms_max_us) noexcept {
    g_rt_loop2ms_last_us = loop2ms_last_us;
    g_rt_loop2ms_max_us = loop2ms_max_us;
}

void ui_update_rt_map_fuel(uint16_t map_fused_bar_x100, uint32_t net_pw_us) noexcept {
    g_rt_map_fused_bar_x100 = map_fused_bar_x100;
    g_rt_net_pw_us = net_pw_us > 65535u ? 65535u : static_cast<uint16_t>(net_pw_us);
}

#if defined(EMS_HOST_TEST)
void ui_test_reset() noexcept {
    ui_init();
}
#endif

}  // namespace ems::app
