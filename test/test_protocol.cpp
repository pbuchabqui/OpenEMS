#include "test/harness.h"
#include "hal/critical_section.h"
#include "test/fixtures.h"
#include "test/ui_helpers.h"

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>

#include "engine/etb_control.h"
#include "hal/etb_driver.h"
#include "engine/torque_manager.h"
#include "engine/calibration.h"
#include "engine/engine_config.h"
#include "app/can_rx_map.h"
#include "hal/adc.h"
#include "hal/system.h"
#include "drv/ckp.h"
#include "drv/map_capture.h"
#include "drv/sensors.h"
#include "hal/flash.h"
#include "hal/nvm_scratch.h"

extern volatile uint32_t ems_test_tim5_cnt;
#include "engine/fuel_calc.h"
#include "engine/ign_calc.h"
#include "engine/auxiliaries.h"
#include "engine/knock.h"
#include "engine/table3d.h"
#include "engine/ecu_sched.h"
#include "engine/quick_crank.h"
#include "engine/transient_fuel.h"
#include "engine/map_estimator.h"
#include "engine/misfire_detect.h"
#include "engine/diagnostic_manager.h"
#include "engine/xtau_autocalib.h"
#include "engine/output_test.h"
#include "engine/engine_config.h"
#include "hal/timer.h"
#include "hal/flash.h"
#include "app/ui_protocol.h"
#include "app/status_bits.h"
#include "hal/crc32.h"

namespace ems::engine {
    int16_t etb_get_idle_spark_trim() noexcept;
}

extern volatile uint32_t ems_test_tim5_ccr1;
extern volatile uint32_t ems_test_tim5_ccr2;
extern volatile uint32_t ems_test_cam_gpio_idr;

using namespace ems::drv;
using namespace ems::engine;
using namespace ems::app;
using namespace ems::hal;

void test_crc32_vectors(void) {
    section("crc32: vetores ISO-HDLC");
    const uint8_t check[9] = {'1','2','3','4','5','6','7','8','9'};
    CHECK_EQ(ems::hal::crc32_calc(check, 9u), 0xCBF43926u, "crc32(\"123456789\")=0xCBF43926");
    CHECK_EQ(ems::hal::crc32_calc(nullptr, 0u), 0x00000000u, "crc32(vazio)=0");
}

void test_legacy_protocol_regression(void) {
    section("ui_protocol legacy: intocado pelo envelope");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();

    uint8_t buf[80] = {};
    const uint8_t q = 'Q';
    ui_feed(&q, 1u);
    uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 12u, "'Q' devolve 12 bytes crus (sem envelope)");
    CHECK_TRUE(memcmp(buf, "OpenEMS_v1.3", 12u) == 0, "assinatura OpenEMS_v1.3");

    const uint8_t c = 'C';
    ui_feed(&c, 1u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_TRUE(n == 2u && buf[0] == 0x00u && buf[1] == 0xAAu, "'C' → ACK+0xAA");

    // read legacy: 'r' page1 off0 len16
    const uint8_t rd[6] = {'r', 0x01u, 0x00u, 0x00u, 0x10u, 0x00u};
    ui_feed(rd, 6u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 16u, "'r' page1 len16 → 16 bytes crus");
    CHECK_EQ(buf[0], ve_table[0][0], "primeiro byte = ve_table[0][0]");

    // write RAM-only legacy: 'x' page1 off0 len1 data=77
    const uint8_t wr[7] = {'x', 0x01u, 0x00u, 0x00u, 0x01u, 0x00u, 77u};
    ui_feed(wr, 7u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_TRUE(n == 1u && buf[0] == 0x00u, "'x' → ACK");
    CHECK_EQ(ve_table[0][0], 77u, "ve_table[0][0]=77 aplicado em RAM");

    const uint8_t d = 'd';
    ui_feed(&d, 1u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_TRUE(n == 1u && (buf[0] & 0x01u) != 0u, "'d' → 1 byte, página 1 dirty");
}

void test_ts_envelope_basic(void) {
    section("envelope TS: assinatura + comms test");
    ems::app::ui_test_reset();

    const uint8_t q = 'Q';
    EnvResp r = env_txn(&q, 1u);
    CHECK_TRUE(r.frame_ok, "resposta com framing válido");
    CHECK_TRUE(r.crc_ok, "CRC32 da resposta confere");
    CHECK_EQ(r.code, 0x00u, "code OK");
    CHECK_TRUE(r.len == 12u && memcmp(r.data, "OpenEMS_v1.3", 12u) == 0,
               "payload = assinatura");

    const uint8_t c = 'C';
    r = env_txn(&c, 1u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u && r.len == 1u &&
               r.data[0] == 0xAAu, "'C' → code OK + magic");

    const uint8_t z = 'Z';  // comando inexistente
    r = env_txn(&z, 1u);
    CHECK_TRUE(r.frame_ok && r.code == 0x83u, "comando desconhecido → 0x83");
}

void test_ts_envelope_crc_reject(void) {
    section("envelope TS: CRC corrompido rejeitado");
    ems::app::ui_test_reset();

    uint8_t frame[16] = {};
    const uint8_t q = 'Q';
    const uint16_t fl = env_frame(frame, &q, 1u);
    frame[fl - 1u] ^= 0xFFu;  // corrompe CRC
    ui_feed(frame, fl);

    uint8_t buf[32] = {};
    const uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 7u, "resposta de erro tem 7 bytes (code sem dados)");
    CHECK_EQ(buf[2], 0x82u, "code 0x82 = CRC error");

    // parser recupera: próximo frame válido responde normalmente
    EnvResp r = env_txn(&q, 1u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "parser recuperado após CRC error");
}

void test_ts_envelope_read_write_burn(void) {
    section("envelope TS: r/w/b com página VE");
    ckp_test_reset(); g_ckp_cap = 0u;  // RPM=0 → burn permitido
    ems::app::ui_test_reset();

    // read: 'r' page1 off0 len16 (forma sem canId)
    const uint8_t rd[6] = {'r', 0x01u, 0x00u, 0x00u, 0x10u, 0x00u};
    EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u && r.len == 16u,
               "'r' 5-args → 16 bytes");
    CHECK_EQ(r.data[0], ve_table[0][0], "dados = ve_table");

    // read com canId à frente (forma TS canónica de 6 args)
    const uint8_t rd7[7] = {'r', 0x00u, 0x01u, 0x00u, 0x00u, 0x10u, 0x00u};
    r = env_txn(rd7, 7u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 16u,
               "'r' com canId=0 → 16 bytes");

    // chunk write: RAM-only, sem burn
    const uint32_t prog_before = ems::hal::nvm_test_program_count();
    const uint8_t wr[10] = {'w', 0x01u, 0x00u, 0x00u, 0x04u, 0x00u, 11u, 22u, 33u, 44u};
    r = env_txn(wr, 10u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'w' chunk → OK");
    CHECK_EQ(ve_table[0][0], 11u, "VE[0][0]=11 aplicado em RAM");
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before,
             "'w' envelope NÃO grava flash (RAM-only)");

    // Estado vivo mudado por trás do buffer (ex.: bake 'Y' da VE aprendida): uma escrita de
    // 1 byte em OUTRA célula não pode reverter a célula alterada.
    ve_table[0][3] = 99u;
    const uint8_t wr1[7] = {'w', 0x01u, 0x00u, 0x00u, 0x01u, 0x00u, 12u};
    r = env_txn(wr1, 7u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'w' de 1 byte → OK");
    CHECK_EQ(ve_table[0][0], 12u, "célula escrita aplicada");
    CHECK_EQ(ve_table[0][3], 99u, "célula alterada por trás do buffer NÃO é revertida");

    // dirty mask (16 bits LE no envelope)
    const uint8_t d = 'd';
    r = env_txn(&d, 1u);
    CHECK_TRUE(r.frame_ok && r.len == 2u && (r.data[0] & 0x01u) != 0u,
               "'d' → 2 bytes, página 1 dirty");

    // burn com motor parado
    const uint8_t burn[2] = {'b', 0x01u};
    r = env_txn(burn, 2u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'b' page1 @ 0 RPM → OK");
    // Blank flash: the first table burn also writes page 0 (layout version).
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before + 2u,
             "1º burn em flash vazia: página 1 + page 0 (versão de layout)");
    r = env_txn(burn, 2u);
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before + 3u,
             "burn seguinte grava só a página pedida");

    r = env_txn(&d, 1u);
    CHECK_TRUE(r.frame_ok && (r.data[0] & 0x01u) == 0u, "dirty limpo após burn");
}

void test_ts_envelope_burn_gate(void) {
    section("envelope TS: burn bloqueado com motor girando");
    ems::app::ui_test_reset();
    ckp_reach_full_sync();  // ~625 RPM com sync completo

    const uint32_t prog_before = ems::hal::nvm_test_program_count();
    const uint8_t burn[2] = {'b', 0x01u};
    EnvResp r = env_txn(burn, 2u);
    CHECK_TRUE(r.frame_ok && r.code == 0x85u, "'b' com RPM alto → 0x85 busy");
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before, "flash intocada");

    // legacy 'b' também bloqueado
    uint8_t buf[8] = {};
    const uint8_t lb[2] = {'b', 0x01u};
    ui_feed(lb, 2u);
    const uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_TRUE(n == 1u && buf[0] == 0x01u, "legacy 'b' com RPM alto → NACK");

    // Cranking sem sync: rpm_x10 == 0, mas o virabrequim gira → burn recusado (gate antigo liberava).
    ckp_test_reset(); g_ckp_cap = 0u;
    for (uint32_t i = 0u; i < 10u; ++i) { ckp_fire(416667u); }  // ~150 RPM, sem gap
    ems_test_tim5_cnt = g_ckp_cap;
    CHECK_EQ(ckp_snapshot().rpm_x10, 0u, "cranking sem sync: rpm_x10 == 0");
    r = env_txn(burn, 2u);
    CHECK_TRUE(r.frame_ok && r.code == 0x85u, "'b' com cranking sem sync → 0x85 busy");
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before, "flash intocada (cranking sem sync)");

    // Ruído de rede 60 Hz num CKP solto (sem gap): NÃO é motor → burn permitido.
    ckp_test_reset(); g_ckp_cap = 0u;
    for (uint32_t i = 0u; i < 40u; ++i) { ckp_fire(1041667u); }
    ems_test_tim5_cnt = g_ckp_cap;
    r = env_txn(burn, 2u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'b' com ruído 60 Hz sem gap → OK");

    ckp_test_reset(); g_ckp_cap = 0u;  // restaura RPM=0 p/ testes seguintes
    ems_test_tim5_cnt = 0u;
}

void test_ts_axes_page(void) {
    section("página 11: eixos de tabela editáveis");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();

    // read: defaults serializados (rpm[0]=500, load[0]=20)
    const uint8_t rd[6] = {'r', 0x0Bu, 0x00u, 0x00u, 0x50u, 0x00u};
    EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 80u, "'r' page11 → 80 bytes");
    const uint16_t rpm0 = static_cast<uint16_t>(r.data[0] | (r.data[1] << 8u));
    const uint16_t load0 = static_cast<uint16_t>(r.data[40] | (r.data[41] << 8u));
    CHECK_EQ(rpm0, 500u, "rpm[0] default = 500");
    CHECK_EQ(load0, 20u, "load[0] default = 20 (0.20 bar)");

    // write monotónico: rpm 400..(passo 400), load 10..(passo 10)
    uint8_t wr[6u + 80u] = {'w', 0x0Bu, 0x00u, 0x00u, 0x50u, 0x00u};
    for (uint8_t i = 0u; i < 20u; ++i) {
        const uint16_t rv = static_cast<uint16_t>(400u + i * 400u);
        const uint16_t lv = static_cast<uint16_t>(10u + i * 10u);
        wr[6u + i * 2u]       = static_cast<uint8_t>(rv & 0xFFu);
        wr[7u + i * 2u]       = static_cast<uint8_t>(rv >> 8u);
        wr[6u + 40u + i * 2u] = static_cast<uint8_t>(lv & 0xFFu);
        wr[7u + 40u + i * 2u] = static_cast<uint8_t>(lv >> 8u);
    }
    r = env_txn(wr, sizeof(wr));
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'w' eixos monotónicos → OK");
    CHECK_EQ(kRpmAxisX10[0], 4000u, "kRpmAxisX10[0]=4000 (400 RPM ×10)");
    CHECK_EQ(kLoadAxisBarX100[19], 200u, "kLoadAxisBarX100[19]=200");

    // write não-monotónico rejeitado, eixos preservados
    wr[6u + 4u] = wr[6u + 0u];  // rpm[2] == rpm[0] → viola monotonicidade
    wr[7u + 4u] = wr[7u + 0u];
    r = env_txn(wr, sizeof(wr));
    CHECK_TRUE(r.frame_ok && r.code == 0x84u, "'w' não-monotónico → 0x84");
    CHECK_EQ(kRpmAxisX10[2], 12000u, "eixos preservados após rejeição");

    // buffer restaurado: 'r' devolve os eixos válidos, não o lixo rejeitado
    r = env_txn(rd, 6u);
    const uint16_t rpm2 = static_cast<uint16_t>(r.data[4] | (r.data[5] << 8u));
    CHECK_EQ(rpm2, 1200u, "'r' pós-rejeição devolve eixo válido (1200)");

    // burn página 11 → NVM slot 9
    const uint32_t prog_before = ems::hal::nvm_test_program_count();
    const uint8_t burn[2] = {'b', 0x0Bu};
    r = env_txn(burn, 2u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'b' page11 → OK");
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before + 1u, "NVM slot 9 gravado");

    // restaura defaults p/ não afetar outros testes
    const uint16_t rpm_def[20] = {500u, 750u, 1000u, 1250u, 1500u, 1750u, 2000u,
                                  2250u, 2500u, 2750u, 3000u, 3500u, 4000u, 4500u,
                                  5000u, 5500u, 6000u, 6500u, 7000u, 8000u};
    const uint16_t load_def[20] = {20u, 30u, 40u, 46u, 52u, 58u, 64u, 70u, 76u, 88u,
                                   94u, 100u, 110u, 130u, 160u, 190u, 220u, 250u,
                                   273u, 300u};
    CHECK_TRUE(table_axes_set(rpm_def, load_def), "defaults restaurados");
}

void test_ts_whole_page_800(void) {
    section("envelope TS: whole-page read de 800B (página 4, lambda 20×20)");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();

    // 'r' page4 off0 count800 numa única transação — exatamente o caso que
    // motivou kEnvMaxChunk historicamente (Comm Manager pede página inteira).
    const uint8_t rd[6] = {'r', 0x04u, 0x00u, 0x00u, 0x20u, 0x03u};  // 0x0320=800
    EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u, "'r' 800B → OK");
    CHECK_EQ(r.len, 800u, "800 bytes devolvidos");
    // primeira célula = lambda_target[0][0] (default 1050)
    const int16_t l00 = static_cast<int16_t>(r.data[0] | (r.data[1] << 8u));
    CHECK_EQ(l00, (int16_t)1050, "lambda[0][0] = 1050");
    // última célula (célula 399) legível e plausível
    const int16_t l_last = static_cast<int16_t>(r.data[798] | (r.data[799] << 8u));
    CHECK_TRUE(l_last > 500 && l_last < 1200, "lambda[19][19] plausível");

    // whole-page 400B das páginas 1/2 também
    const uint8_t rd1[6] = {'r', 0x01u, 0x00u, 0x00u, 0x90u, 0x01u};  // 400
    r = env_txn(rd1, 6u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 400u, "'r' VE 400B → OK");
    CHECK_EQ(r.data[0], ems::engine::ve_table[0][0], "VE[0][0] confere");
    CHECK_EQ(r.data[399], ems::engine::ve_table[19][19], "VE[19][19] confere");
}

void test_adaptives_reset_cmd_z(void) {
    section("protocolo: 'Z' learn session reset (STFT+accum+LTFT shadow)");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();

    // Gera hits e STFT não-zero
    fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    for (int i = 0; i < 5; ++i) {
        fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    }
    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);
    CHECK_TRUE(fuel_ltft_accum_hits(mi, ri) > 0u, "hits antes do Z");
    CHECK_TRUE(fuel_get_stft_pct_x10() != 0 || g_stft_integrator_x1000 != 0,
               "STFT/integrador activo antes do Z");

    // Comando legacy 'Z': o 1º byte só arma (0x02) e não zera nada
    ems::app::ui_rx_byte(static_cast<uint8_t>('Z'));
    ems::app::ui_process();
    uint8_t arm = 0xFFu;
    CHECK_TRUE(ems::app::ui_tx_pop(arm), "Z armado produz byte TX");
    CHECK_EQ(arm, 0x02u, "Z (1ª vez) → ACK armado");
    CHECK_TRUE(fuel_ltft_accum_hits(mi, ri) > 0u, "Z armado não zera o acumulador");
    // 2ª vez dentro da janela → executa, ACK 0x00
    ems::app::ui_rx_byte(static_cast<uint8_t>('Z'));
    ems::app::ui_process();
    uint8_t ack = 0xFFu;
    bool got = false;
    for (int i = 0; i < 16; ++i) {
        if (ems::app::ui_tx_pop(ack)) { got = true; break; }
    }
    CHECK_TRUE(got, "Z produz byte TX");
    CHECK_EQ(ack, 0x00u, "Z → ACK OK");

    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 0u, "Z zera hits do acumulador");
    CHECK_EQ(fuel_get_stft_pct_x10(), 0, "Z zera STFT");
    CHECK_EQ(g_stft_integrator_x1000, 0, "Z zera integrador");
    CHECK_EQ(g_dbg_ltft_accum_accepted, 0u, "Z zera contadores accum");
}

void test_ltft_apply_cmd_y(void) {
    section("protocolo: 'Y' apply LEARN ready → VE (manual)");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();
    ltft_apply_burn_ve = 0u;

    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);

    // Aquece STFT e acumula até ready
    for (int n = 0; n < 150; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1020, 900, true, false, false, 5000u, 500u);
    }
    fuel_ltft_accum_reset();
    ve_table[mi][ri] = 100u;
    g_dbg_ltft_accum_commits = 0u;
    fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    for (uint16_t n = 0u; n < kLtftAccumReadyHits; ++n) {
        fuel_update_stft(30000u, 100u, 1000, 1000, 900, true, false, false, 5000u, 500u);
    }
    CHECK_TRUE(fuel_ltft_accum_cell_ready(mi, ri), "célula ready antes do Y");
    CHECK_EQ(ve_table[mi][ri], 100u, "VE intacta antes do Y");

    // Comando legacy 'Y' → ACK + n_commits
    while (true) {
        uint8_t dump = 0;
        if (!ems::app::ui_tx_pop(dump)) break;
    }
    ems::app::ui_rx_byte(static_cast<uint8_t>('Y'));
    ems::app::ui_process();
    uint8_t a0 = 0xFFu, a1 = 0xFFu;
    CHECK_TRUE(ems::app::ui_tx_pop(a0) && ems::app::ui_tx_pop(a1), "Y armado produz 2 bytes TX");
    CHECK_EQ(a0, 0x02u, "Y (1ª vez) → ACK armado");
    CHECK_EQ(ve_table[mi][ri], 100u, "Y armado não grava a VE");
    ems::app::ui_rx_byte(static_cast<uint8_t>('Y'));
    ems::app::ui_process();
    uint8_t b0 = 0xFFu, b1 = 0xFFu;
    bool g0 = ems::app::ui_tx_pop(b0);
    bool g1 = ems::app::ui_tx_pop(b1);
    CHECK_TRUE(g0 && g1, "Y produz 2 bytes TX");
    CHECK_EQ(b0, 0x00u, "Y → ACK OK");
    CHECK_TRUE(b1 >= 1u, "Y → n_commits ≥ 1");
    CHECK_TRUE(g_dbg_ltft_accum_commits >= 1u, "commit registado");
    CHECK_TRUE(ve_table[mi][ri] > 100u, "Y alterou VE");
    CHECK_FALSE(fuel_ltft_accum_cell_ready(mi, ri), "stats limpos pós-Y");

    ve_table[mi][ri] = 88u;
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();
}

// Interlock de 'Y'/'Z': arma no 1º byte, executa no 2º dentro da janela de 5 s.
void test_destructive_cmd_interlock(void) {
    section("protocolo: interlock de 'Y'/'Z' (arme + execute)");
    ems::app::ui_test_reset();
    auto send = [](char c) {
        while (true) { uint8_t d = 0; if (!ems::app::ui_tx_pop(d)) break; }
        ems::app::ui_rx_byte(static_cast<uint8_t>(c));
        ems::app::ui_process();
        uint8_t r = 0xFFu;
        ems::app::ui_tx_pop(r);
        while (true) { uint8_t d = 0; if (!ems::app::ui_tx_pop(d)) break; }
        return r;
    };
    CHECK_EQ(send('Z'), 0x02u, "Z solto só arma");
    host_advance_millis(5100u);                   // janela vencida
    CHECK_EQ(send('Z'), 0x02u, "Z depois de 5 s arma de novo, não executa");
    CHECK_EQ(send('Y'), 0x02u, "outro comando não herda o arme do Z");
    CHECK_EQ(send('Z'), 0x02u, "Z depois de Y volta a armar");
    host_advance_millis(1000u);
    CHECK_EQ(send('Z'), 0x00u, "Z repetido em 1 s executa");
    CHECK_EQ(send('Z'), 0x02u, "execução consome o arme");
}

// Regressão: hit LEARN na célula dominante do trace VE (não no canto floor).
// Em 2000 rpm / 110 kPa exactos, floor = (1750,100) e nearest = (2000,110).
void test_ltft_hit_matches_ve_dominant_cell(void) {
    section("LEARN hit = célula dominante do VE (nearest, não floor)");
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();

    const uint32_t rpm_x10 = 20000u;   // 2000 rpm — nó exacto do eixo
    const uint16_t map_x100 = 110u;    // 110 kPa — nó exacto

    const uint8_t ri_near = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, rpm_x10);
    const uint8_t mi_near = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, map_x100);
    const uint8_t ri_floor = table_axis_index(kRpmAxisX10, kTableAxisSize, rpm_x10);
    const uint8_t mi_floor = table_axis_index(kLoadAxisBarX100, kTableAxisSize, map_x100);

    CHECK_EQ(ri_near, 6u, "nearest rpm 2000 → idx 6");
    CHECK_EQ(mi_near, 12u, "nearest map 110 → idx 12");
    CHECK_EQ(ri_floor, 5u, "floor rpm 2000 → idx 5 (pré-fix bug)");
    CHECK_EQ(mi_floor, 11u, "floor map 110 → idx 11 (pré-fix bug)");
    CHECK_TRUE(ri_near != ri_floor && mi_near != mi_floor,
               "caso de teste: floor ≠ nearest nos dois eixos");

    // 1 prev + N hits em regime estável
    fuel_update_stft(rpm_x10, map_x100, 1000, 1010, 900, true, false, false, 5000u, 500u);
    for (int i = 0; i < 8; ++i) {
        fuel_update_stft(rpm_x10, map_x100, 1000, 1010, 900, true, false, false, 5000u, 500u);
    }

    CHECK_EQ(fuel_ltft_accum_hits(mi_near, ri_near), 8u,
             "hits na célula dominante (2000×110) — igual ao trace VE");
    CHECK_EQ(fuel_ltft_accum_hits(mi_floor, ri_floor), 0u,
             "zero hits na célula floor (1750×100) — era o bug");
    // Também não deve espalhar para os outros cantos do rectângulo bilineal
    CHECK_EQ(fuel_ltft_accum_hits(mi_near, ri_floor), 0u, "sem hit no canto misto A");
    CHECK_EQ(fuel_ltft_accum_hits(mi_floor, ri_near), 0u, "sem hit no canto misto B");

    fuel_ltft_accum_reset();
    fuel_reset_adaptives();
}

void test_ltft_accum_page12(void) {
    section("página 12: LTFT accum export (hits u8 + mean_stft i8)");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    fuel_reset_adaptives();
    fuel_ltft_accum_reset();

    const uint8_t ri = table_axis_nearest_index(kRpmAxisX10, kTableAxisSize, 30000u);
    const uint8_t mi = table_axis_nearest_index(kLoadAxisBarX100, kTableAxisSize, 100u);

    // 1 prev + 5 hits com err residual
    fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    for (int i = 0; i < 5; ++i) {
        fuel_update_stft(30000u, 100u, 1000, 1010, 900, true, false, false, 5000u, 500u);
    }
    CHECK_EQ(fuel_ltft_accum_hits(mi, ri), 5u, "5 hits na célula");

    uint8_t buf[kLtftAccumPageSize] = {};
    fuel_ltft_accum_export(buf, kLtftAccumPageSize);
    const uint16_t idx = static_cast<uint16_t>(mi) * kTableAxisSize + ri;
    CHECK_EQ(buf[idx] & 0x7Fu, 5u, "export hits[map][rpm] = 5");
    CHECK_EQ(buf[idx] & 0x80u, 0u, "export ready bit clear com 5 hits");
    // mean STFT i8 no 2º half
    const int8_t mean_wire = static_cast<int8_t>(buf[kTableCells + idx]);
    CHECK_EQ(static_cast<int>(mean_wire),
             static_cast<int>(fuel_ltft_accum_mean_stft_x10(mi, ri)),
             "export mean_stft confere");

    // Leitura via protocolo page 12 (800 B)
    const uint8_t rd[6] = {'r', 0x0Cu, 0x00u, 0x00u, 0x20u, 0x03u};  // 800
    EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u, "'r' page12 800B → OK");
    CHECK_EQ(r.len, 800u, "page12 len 800");
    CHECK_EQ(r.data[idx], 5u, "page12 wire hits = 5 (ready bit clear)");

    fuel_ltft_accum_reset();
    fuel_reset_adaptives();
}

void test_ltft_page_offsets_20(void) {
    section("página 10: offsets do layout 20×20 (mult 400 + add 10×10)");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    ems::hal::nvm_test_reset();

    // grava células de canto e lê a página inteira
    CHECK_TRUE(ems::hal::nvm_write_ltft(19u, 19u, 21), "ltft[19][19]=21");
    CHECK_TRUE(ems::hal::nvm_write_ltft_add(9u, 9u, -7), "add[9][9]=-7");
    const uint8_t rd[6] = {'r', 0x0Au, 0x00u, 0x00u, 0xF4u, 0x01u};  // 500
    EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 500u, "'r' page10 → 500B");
    // mult[m=19][r=19] no byte 19*20+19 = 399
    CHECK_EQ(static_cast<int8_t>(r.data[399]), (int8_t)21, "mult[19][19] no byte 399");
    // add[m=9][r=9] no byte 400 + 9*10+9 = 499
    CHECK_EQ(static_cast<int8_t>(r.data[499]), (int8_t)-7, "add[9][9] no byte 499");
}

void test_map_capture_protocol(void) {
    section("protocolo: 'M' arma a captura de MAP; página 0x0E é só de leitura");
    ems::app::ui_test_reset();
    ems::drv::map_capture_reset();
    // Antes de armar: cabeçalho zerado, estado IDLE.
    const uint8_t rd[6] = {'r', 0x0Eu, 0x00u, 0x00u, 0x18u, 0x00u};   // 24 B de cabeçalho
    EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u && r.len == 24u, "'r' página 0x0E, cabeçalho 24 B");
    CHECK_EQ(r.data[1], 0u, "estado IDLE antes de armar");

    uint8_t ack[4] = {};
    const uint8_t m = 'M';
    ui_feed(&m, 1u);
    const uint16_t n = ui_drain(ack, sizeof(ack));
    CHECK_TRUE(n == 1u && ack[0] == 0x00u, "'M' → ACK");
    r = env_txn(rd, 6u);
    CHECK_EQ(r.data[1], 1u, "depois de 'M': ARMED");
    CHECK_EQ(r.data[6], ems::drv::kMapCaptureMaxCycles, "ciclos pedidos = máximo");
    CHECK_EQ(static_cast<uint16_t>(r.data[16] | (r.data[17] << 8u)),
             ems::engine::cfg::g_eng_cfg.trigger_tooth0_engine_deg, "offset do gatilho no cabeçalho");

    // Leitura de amostras além do cabeçalho: página inteira acessível por offset.
    const uint8_t rd_tail[6] = {'r', 0x0Eu, 0x14u, 0x0Au, 0x04u, 0x00u};   // offset 0x0A14 = 2580, 4 B
    r = env_txn(rd_tail, 6u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 4u, "'r' dentro da página (offset 2580)");
    // Fora da página: recusado.
    const uint8_t rd_oob[6] = {'r', 0x0Eu, 0xFFu, 0x0Bu, 0x10u, 0x00u};   // offset 3071 + 16 B > 2808
    r = env_txn(rd_oob, 6u);
    CHECK_TRUE(r.frame_ok && r.code != 0x00u, "'r' fora da página 0x0E recusado");

    // Escrita recusada, página intacta.
    const uint8_t wr[8] = {'w', 0x0Eu, 0x00u, 0x00u, 0x02u, 0x00u, 0x55u, 0x55u};
    r = env_txn(wr, 8u);
    CHECK_TRUE(r.frame_ok && r.code != 0x00u, "'w' na página 0x0E recusado");
    r = env_txn(rd, 6u);
    CHECK_EQ(r.data[1], 1u, "página intacta depois da escrita recusada");

    // Capturando: 'M' é recusado.
    ems::drv::CkpSnapshot s{};
    s.state = ems::drv::SyncState::FULL_SYNC; s.cmp_confirms = 2u; s.phase_A = true; s.tooth_index = 0u;
    ems::drv::map_capture_on_tooth(s, 1234u, true);
    ui_feed(&m, 1u);
    const uint16_t n2 = ui_drain(ack, sizeof(ack));
    CHECK_TRUE(n2 == 1u && ack[0] == 0x01u, "'M' durante a captura → NACK");
    ems::drv::map_capture_reset();
}

void test_ltft_pages_reject_writes(void) {
    section("páginas 0x0A e 0x0C: escrita recusada, leitura intacta");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    ems::hal::nvm_test_reset();

    CHECK_TRUE(ems::hal::nvm_write_ltft(0u, 0u, 9), "ltft[0][0]=9");
    const uint8_t w10[8] = {'w', 0x0Au, 0x00u, 0x00u, 0x02u, 0x00u, 0x77u, 0x77u};
    EnvResp w = env_txn(w10, 8u);
    CHECK_TRUE(w.frame_ok && w.code != 0x00u, "'w' page10 → erro");
    const uint8_t w12[8] = {'w', 0x0Cu, 0x00u, 0x00u, 0x02u, 0x00u, 0x55u, 0x55u};
    w = env_txn(w12, 8u);
    CHECK_TRUE(w.frame_ok && w.code != 0x00u, "'w' page12 → erro");

    const uint8_t rd[6] = {'r', 0x0Au, 0x00u, 0x00u, 0xF4u, 0x01u};
    EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'r' page10 → OK");
    CHECK_EQ(static_cast<int8_t>(r.data[0]), (int8_t)9, "page10 byte 0 segue o NVM (9)");
}

// Formas de wire que o TunerStudio REAL emite quando pageIdentifier usa o
// prefixo \$tsCanId (obrigatório em msEnvelope_1.0, confirmado contra os
// projetos Speeduino 202501.6 e rusEFI): toda página fica com identificador
// de 2 bytes (canId+page), logo 'w'/'b' chegam sempre com 1 byte a mais do
// que a forma "sem canId" testada em test_ts_envelope_read_write_burn.
void test_ts_envelope_canid_forms(void) {
    section("envelope TS: formas com \\$tsCanId (write/burn/och)");
    ckp_test_reset(); g_ckp_cap = 0u;  // RPM=0 → burn permitido
    ems::app::ui_test_reset();

    // och lê página 3 → update_realtime_page() → get_ve(rpm, map_bar_x100), que
    // faz assert em map válido. map_bar_x1000 só é populado depois de pelo menos
    // uma sample_fast_channels() (5× sensors_on_tooth(), kFastSamplesPerRev=12 /
    // kRealTeethPerRev=58) seguida do commit staging→committed.
    sensor_setup(); sensors_init();
    {
        ems::drv::CkpSnapshot snap{};
        snap.tooth_period_ns = 160000u;
        snap.rpm_x10 = 62500u;
        for (int i = 0; i < 5; ++i) { sensors_on_tooth(snap); }
        sensors_test_tick_100ms();
    }

    // write canId-prefixed: 'w' canId(0) page(1) off(2) len(2) data(4)
    const uint32_t prog_before = ems::hal::nvm_test_program_count();
    const uint8_t wr[11] = {'w', 0x00u, 0x01u, 0x00u, 0x00u, 0x04u, 0x00u, 55u, 66u, 77u, 88u};
    EnvResp r = env_txn(wr, 11u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'w' canId+page+off+len → OK");
    CHECK_EQ(ve_table[0][0], 55u, "VE[0][0]=55 aplicado (forma canId)");
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before,
             "'w' canId não grava flash (RAM-only)");

    // burn canId-prefixed: 'b' canId(0) page(1) — 3 bytes total
    const uint8_t burn[3] = {'b', 0x00u, 0x01u};
    r = env_txn(burn, 3u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'b' canId+page → OK");
    CHECK_EQ(ems::hal::nvm_test_program_count(), prog_before + 1u,
             "burn (forma canId) gravou 1 página");

    // ochGetCommand real: 'r' canId(0) page(3) off(0) count(66) — 7 bytes
    const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x42u, 0x00u};
    r = env_txn(och, 7u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u && r.len == 66u,
               "och via 'r' canId+page3+off0+count66 → 66 bytes");
}

// Byte que abre um envelope e nunca é completado: depois do timeout entre bytes o parser volta
// a IDLE e o próximo comando é respondido (antes engolia comandos até chegar byte suficiente).
void test_ui_parser_interbyte_timeout(void) {
    section("ui parser: timeout entre bytes ressincroniza após envelope incompleto");
    ems::app::ui_test_reset();
    const uint8_t open_env[1] = {0x01u};          // byte alto do size → ENV_SIZE_LO
    ui_feed(open_env, 1u);
    host_advance_millis(400u);                    // > kParseByteTimeoutMs (250)
    const uint8_t q[1] = {static_cast<uint8_t>('Q')};
    ui_feed(q, 1u);
    uint8_t out[64] = {};
    const uint16_t n = ui_drain(out, sizeof(out));
    CHECK_TRUE(n >= 4u, "'Q' depois do timeout devolve a assinatura");

    // Sem esperar o timeout o comando seguinte é consumido como parte do envelope.
    ems::app::ui_test_reset();
    ui_feed(open_env, 1u);
    host_advance_millis(10u);
    ui_feed(q, 1u);
    CHECK_EQ(ui_drain(out, sizeof(out)), 0u, "dentro do prazo: 'Q' é byte do envelope (sem resposta)");
}

// CLT/IAT acima de 87 °C não podem ser cortados (campo sem sinal, °C + 40).
void test_och_clt_above_87c(void) {
    section("OCH: CLT 105 °C chega como 145 (°C+40) e IAT 20 °C como 60");
    ems::app::ui_test_reset();
    sensor_setup();
    sensors_init();
    sensors_set_bench_clt_iat(true, 1050, 200);
    sensors_test_tick_100ms();
    const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x56u, 0x00u};
    EnvResp r = env_txn(och, 7u);
    CHECK_EQ(r.data[4], 145u, "clt_p40 = 105 + 40");
    CHECK_EQ(r.data[5], 60u, "iat_p40 = 20 + 40");
    sensors_set_bench_clt_iat(false, 0, 0);
}

// CR/LF soltos não iniciam envelope: o 'Q' seguinte ainda responde.
void test_ui_parser_stray_control_bytes(void) {
    section("ui parser: byte de controle solto (CR/LF) não engole o próximo comando");
    ems::app::ui_test_reset();
    const uint8_t in[2] = {0x0Au, static_cast<uint8_t>('Q')};
    ui_feed(in, 2u);
    uint8_t out[64] = {};
    const uint16_t n = ui_drain(out, sizeof(out));
    CHECK_TRUE(n >= 4u, "'Q' após 0x0A devolve a assinatura");
}

// OCH page3: STATUS_SENSOR_FAULT acende com Vbatt fora de 6..18 V
void test_och_vbatt_fault_status(void) {
    section("OCH: STATUS_SENSOR_FAULT acende só com vbatt_fault");
    using namespace ems::hal;
    ems::app::ui_test_reset();
    sensor_setup();
    sensors_init();
    sensors_set_bench_clt_iat(false, 0, 0);
    const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x56u, 0x00u};
    auto status_now = [&]() {
        EnvResp r = env_txn(och, 7u);
        uint16_t st = 0u;
        std::memcpy(&st, r.data + 12, 2u);
        return st;
    };
    adc_test_set_raw_secondary(AdcSecondaryChannel::VBATT, 2730u);   // ~12 V
    sensors_test_tick_100ms();
    CHECK_EQ(sensors_get().fault_bits, 0u, "pré-condição: nenhum sensor em falha");
    CHECK_TRUE((status_now() & ems::app::STATUS_SENSOR_FAULT) == 0u, "Vbatt ok: bit apagado");
    adc_test_set_raw_secondary(AdcSecondaryChannel::VBATT, 0u);      // divisor aberto
    sensors_test_tick_100ms();
    CHECK_TRUE((status_now() & ems::app::STATUS_SENSOR_FAULT) != 0u, "Vbatt fora da faixa: bit aceso");
    adc_test_set_raw_secondary(AdcSecondaryChannel::VBATT, 2730u);
    sensors_test_tick_100ms();
    CHECK_TRUE((status_now() & ems::app::STATUS_SENSOR_FAULT) == 0u, "Vbatt volta: bit apagado");
}

// OCH page3: status bits 13/14 + tcReduction/spark @ reserved[31..]
void test_och_launch_tc_status(void) {
    section("OCH: launch/TC status bits + reduction scalars");
    ems::app::ui_test_reset();
    ems::engine::torque_manager_reset();
    etb_cal_valid = 1u;
    sensor_setup();
    sensors_init();
    {
        ems::drv::CkpSnapshot snap{};
        snap.tooth_period_ns = 160000u;
        snap.rpm_x10 = 62500u;
        for (int i = 0; i < 5; ++i) { sensors_on_tooth(snap); }
        sensors_test_tick_100ms();
    }

    // Idle latches → bits clear
    {
        const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x56u, 0x00u};  // 86B
        EnvResp r = env_txn(och, 7u);
        CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u && r.len == 86u,
                   "och 86B OK");
        uint16_t st = 0u;
        std::memcpy(&st, r.data + 12, 2u);
        CHECK_TRUE((st & ems::app::STATUS_LAUNCH_ACTIVE) == 0u, "no launch bit idle");
        CHECK_TRUE((st & ems::app::STATUS_TC_ACTIVE) == 0u, "no TC bit idle");
        uint16_t tcr = 0u;
        std::memcpy(&tcr, r.data + 45, 2u);
        CHECK_EQ(tcr, 0u, "tcReduction=0 idle");
        CHECK_EQ(r.data[47], 0u, "spark retard=0 idle");
    }

    // Arm launch → STATUS_LAUNCH_ACTIVE
    ems::engine::torque_launch_force_enable(1u);
    ems::engine::launch_rpm_x10 = 45000u;
    ems::engine::launch_etb_pct_x10 = 600u;
    ems::engine::launch_app_arm_x10 = 200u;
    ems::engine::launch_app_disarm_x10 = 50u;
    {
        ems::drv::CkpSnapshot snap{};
        snap.rpm_x10 = 50000u;
        ems::drv::SensorData sens{};
        sens.app_pct_x10 = 800u;
        (void)ems::engine::torque_manager_update(snap, sens, true, false, false, 8500u, 2u);
        CHECK_EQ(ems::engine::torque_manager_test_get_launch_active(), 1u, "launch latched");
        const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x56u, 0x00u};
        EnvResp r = env_txn(och, 7u);
        uint16_t st = 0u;
        std::memcpy(&st, r.data + 12, 2u);
        CHECK_TRUE((st & ems::app::STATUS_LAUNCH_ACTIVE) != 0u, "STATUS_LAUNCH_ACTIVE set");
    }
    ems::engine::torque_launch_force_enable(0u);
    ems::engine::torque_manager_reset();

    // External slip TC → STATUS_TC_ACTIVE + reduction scalar
    ems::engine::tc_enable = 1u;
    ems::engine::tc_max_reduction_pct_x10 = 800u;
    ems::engine::tc_spark_retard_max_deg = 12u;
    ems::engine::tc_reduction_rate_x10 = 10000u;
    {
        ems::drv::CkpSnapshot snap{};
        snap.rpm_x10 = 30000u;
        ems::drv::SensorData sens{};
        sens.app_pct_x10 = 1000u;
        (void)ems::engine::torque_manager_update(snap, sens, true, false, false, 8500u, 2u);
        ems::engine::torque_tc_set_external_slip_pct_x10(500u);
        for (int i = 0; i < 20; ++i) {
            (void)ems::engine::torque_manager_update(snap, sens, true, false, false, 8500u, 2u);
        }
        CHECK_TRUE(ems::engine::torque_manager_test_get_tc_reduction() > 0u, "TC latched >0");
        const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x56u, 0x00u};
        EnvResp r = env_txn(och, 7u);
        uint16_t st = 0u;
        std::memcpy(&st, r.data + 12, 2u);
        CHECK_TRUE((st & ems::app::STATUS_TC_ACTIVE) != 0u, "STATUS_TC_ACTIVE set");
        uint16_t tcr = 0u;
        std::memcpy(&tcr, r.data + 45, 2u);
        CHECK_EQ(tcr, ems::engine::torque_manager_test_get_tc_reduction(),
                 "och tcReduction matches latch");
        CHECK_TRUE(r.data[47] > 0u, "och torqueSparkRetard > 0 under TC");
    }
    ems::engine::torque_tc_clear_external_slip();
    ems::engine::tc_enable = 0u;
    ems::engine::torque_manager_reset();
}

// OCH page3 byte 63 = live VE at the current rpm x MAP point. It used to be
// overwritten by a constant 0 diagnostic byte, so the dashboard and
// TunerStudio showed VE 0. Bytes 22 and 36 are reserved (always 0).
void test_och_live_ve_byte(void) {
    section("OCH: byte 63 = live VE (not overwritten)");
    ems::app::ui_test_reset();
    sensor_setup();
    sensors_init();
    {
        ems::drv::CkpSnapshot snap{};
        snap.tooth_period_ns = 160000u;
        snap.rpm_x10 = 62500u;
        for (int i = 0; i < 5; ++i) { sensors_on_tooth(snap); }
        sensors_test_tick_100ms();
    }
    uint8_t saved[ems::engine::kTableAxisSize][ems::engine::kTableAxisSize];
    std::memcpy(saved, ems::engine::ve_table, sizeof(saved));
    std::memset(ems::engine::ve_table, 83, sizeof(saved));
    const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x56u, 0x00u};
    EnvResp r = env_txn(och, 7u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u && r.len == 86u, "och 86B OK");
    CHECK_EQ(r.data[63], 83u, "byte 63 = live VE from a flat 83 table");
    CHECK_EQ(r.data[22], 0u, "byte 22 reserved = 0");
    CHECK_EQ(r.data[36], 0u, "byte 36 reserved = 0");
    CHECK_EQ(static_cast<uint8_t>(r.data[13] & 0x04u), 0u, "status bit 10 reserved = 0");
    std::memcpy(ems::engine::ve_table, saved, sizeof(saved));
}

void test_ts_envelope_signature_via_r(void) {
    section("envelope TS: 'r' page 0x0F → assinatura (convenção Comm Manager)");
    ems::app::ui_test_reset();

    // 'r' canId(0) page(0x0F) off(0) count(0) — o Comm Manager real do
    // TunerStudio usa esta pseudo-página para validar o controlador após a
    // conexão, distinta do probe leve 'Q' cru da fase de deteção/wizard
    // (confirmado no comms.cpp real do Speeduino: "cmd == 0x0f → Request
    // for signature"). off/count no pedido são ignorados para esta página.
    const uint8_t req[7] = {'r', 0x00u, 0x0Fu, 0x00u, 0x00u, 0x00u, 0x00u};
    EnvResp r = env_txn(req, 7u);
    CHECK_TRUE(r.frame_ok && r.crc_ok && r.code == 0x00u, "'r' page 0x0F → OK");
    CHECK_TRUE(r.len == 12u && memcmp(r.data, "OpenEMS_v1.3", 12u) == 0,
               "payload = assinatura OpenEMS_v1.3");

    // forma sem canId (6 bytes) também deve funcionar
    const uint8_t req6[6] = {'r', 0x0Fu, 0x00u, 0x00u, 0x00u, 0x00u};
    r = env_txn(req6, 6u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 12u,
               "'r' page 0x0F sem canId → também OK");
}

void test_page0_tail_fields_do_not_collide(void) {
    section("page0: capture polarity / DFCO ramp / MAP window keep their own bytes");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    const uint8_t s_pol = ems::engine::capture_polarity;
    const uint16_t s_ramp = ems::engine::decel_cut_ramp_ms;
    const uint8_t s_mwe = ems::engine::map_window_enable;
    const uint16_t s_mwo = ems::engine::map_window_open_deg;
    const uint16_t s_mwl = ems::engine::map_window_len_deg;
    ems::engine::capture_polarity = 0x02u;
    ems::engine::decel_cut_ramp_ms = 0x0155u;
    ems::engine::map_window_enable = 1u;
    ems::engine::map_window_open_deg = 0x0123u;
    ems::engine::map_window_len_deg = 0x0045u;

    const uint8_t rd[6] = {'r', 0x00u, 0x02u, 0x01u, 0x0Cu, 0x00u};  // off 258, 12 B
    const EnvResp r = env_txn(rd, 6u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 12u, "'r' page0 258..269 OK");
    CHECK_EQ(r.data[0], 0x02u, "258 = capture polarity");
    CHECK_EQ(r.data[1] | (r.data[2] << 8u), 0x0155u, "259..260 = DFCO ramp ms");
    CHECK_EQ(r.data[6], 1u, "264 = MAP window enable");
    CHECK_EQ(r.data[8] | (r.data[9] << 8u), 0x0123u, "266..267 = MAP window open");
    CHECK_EQ(r.data[10] | (r.data[11] << 8u), 0x0045u, "268..269 = MAP window len");

    ems::engine::capture_polarity = s_pol;
    ems::engine::decel_cut_ramp_ms = s_ramp;
    ems::engine::map_window_enable = s_mwe;
    ems::engine::map_window_open_deg = s_mwo;
    ems::engine::map_window_len_deg = s_mwl;
}

namespace {
// 'r' of page 0 bytes [off, off+len) through the TS envelope.
EnvResp page0_read(uint16_t off, uint16_t len) {
    const uint8_t rd[6] = {'r', 0x00u, static_cast<uint8_t>(off & 0xFFu),
                           static_cast<uint8_t>(off >> 8u),
                           static_cast<uint8_t>(len & 0xFFu), static_cast<uint8_t>(len >> 8u)};
    return env_txn(rd, 6u);
}
// 'w' of page 0 bytes through the TS envelope (RAM only, like TunerStudio).
EnvResp page0_write(uint16_t off, const uint8_t* data, uint16_t len) {
    uint8_t w[6 + 32] = {'w', 0x00u, static_cast<uint8_t>(off & 0xFFu),
                         static_cast<uint8_t>(off >> 8u),
                         static_cast<uint8_t>(len & 0xFFu), static_cast<uint8_t>(len >> 8u)};
    std::memcpy(w + 6, data, len);
    return env_txn(w, static_cast<uint16_t>(6u + len));
}
EnvResp och_read() {
    const uint8_t och[7] = {'r', 0x00u, 0x03u, 0x00u, 0x00u, 0x56u, 0x00u};
    return env_txn(och, 7u);
}
}  // namespace

void test_install_engine_config_per_field(void) {
    section("install: an invalid engine field is rejected alone and reported");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    const ems::engine::cfg::EngineConfigRam saved = ems::engine::cfg::g_eng_cfg;

    // Engine block 2..13: displacement 1600, injector 5000 (invalid > 3000),
    // AFR 14.70, MAP ref 1.00, trigger 84, EOI 355.
    uint8_t blk[12];
    const uint16_t v[6] = {1600u, 5000u, 1470u, 100u, 84u, 355u};
    std::memcpy(blk, v, sizeof(v));
    const uint16_t inj_before = ems::engine::cfg::g_eng_cfg.injector_flow_cc_min;
    const uint8_t cl_before = ems::engine::closed_loop_enable;
    const uint16_t kp_before = ems::engine::stft_kp_x100;
    // Partial write right after reset, before any read (the rest of page 0
    // must keep its live values, not become zero).
    const EnvResp w = page0_write(2u, blk, 12u);
    CHECK_EQ(ems::engine::closed_loop_enable, cl_before, "partial write keeps closed loop");
    CHECK_EQ(ems::engine::stft_kp_x100, kp_before, "partial write keeps STFT gain");
    CHECK_TRUE(w.frame_ok && w.code == 0x00u, "page0 write accepted");
    CHECK_EQ(ems::engine::cfg::g_eng_cfg.displacement_cc, 1600u, "valid displacement applied");
    CHECK_EQ(ems::engine::cfg::g_eng_cfg.stoich_afr_x100, 1470u, "valid AFR applied");
    CHECK_EQ(ems::engine::cfg::g_eng_cfg.trigger_tooth0_engine_deg, 84u, "valid trigger offset applied");
    CHECK_EQ(ems::engine::cfg::g_eng_cfg.injector_flow_cc_min, inj_before,
             "invalid injector flow keeps the previous value");
    const EnvResp o = och_read();
    CHECK_TRUE(o.frame_ok && o.len == 86u, "och read");
    CHECK_EQ(o.data[32], 0x02u, "OCH 32: reject mask names the injector field (bit1)");

    const uint16_t fix = 440u;
    page0_write(4u, reinterpret_cast<const uint8_t*>(&fix), 2u);
    CHECK_EQ(ems::engine::cfg::g_eng_cfg.injector_flow_cc_min, 440u, "corrected field applies");
    CHECK_EQ(och_read().data[32], 0u, "reject mask clears");

    ems::engine::cfg::g_eng_cfg = saved;
}

void test_install_timing_light_mode(void) {
    section("install: timing-light mode fixes the advance; fine offset in 0.1 deg");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();

    // 270 enable, 272 advance 12.0 deg, 274 fine trim -0.3 deg
    const int16_t adv = 120, fine = -3;
    uint8_t blk[6] = {1u, 0u, 0u, 0u, 0u, 0u};
    std::memcpy(blk + 2, &adv, 2u);
    std::memcpy(blk + 4, &fine, 2u);
    CHECK_TRUE(page0_write(270u, blk, 6u).code == 0x00u, "page0 270..275 write");
    CHECK_EQ(ems::engine::timing_light_enable, 1u, "mode on");
    CHECK_EQ(ems::engine::ign_running_advance_x10(345), 120, "computed 34.5 -> fixed 12.0");
    CHECK_EQ(ems::engine::trigger_fine_x10, -3, "fine trim -0.3");
    const EnvResp r = page0_read(270u, 6u);
    CHECK_TRUE(r.len == 6u && r.data[0] == 1u && r.data[2] == 120u && r.data[4] == 0xFDu,
               "read back 270..275");
    CHECK_EQ(och_read().data[33], 1u, "OCH 33: timing light flag");

    // Out of range values clamp; a power cycle always comes back in normal mode.
    const int16_t big = 999, far = 200;
    std::memcpy(blk + 2, &big, 2u);
    std::memcpy(blk + 4, &far, 2u);
    page0_write(270u, blk, 6u);
    CHECK_EQ(ems::engine::timing_light_advance_x10, 300, "advance clamped to 30.0");
    CHECK_EQ(ems::engine::trigger_fine_x10, 50, "fine trim clamped to +5.0");
    uint8_t page[512] = {};
    std::memcpy(page + 270, blk, 6u);
    ems::engine::apply_page0_timing(page, sizeof(page), true);
    CHECK_EQ(ems::engine::timing_light_enable, 0u, "boot: timing light always off");
    CHECK_EQ(ems::engine::ign_running_advance_x10(345), 345, "normal mode: computed advance");

    blk[0] = 0u;
    const int16_t zero = 0;
    std::memcpy(blk + 4, &zero, 2u);
    std::memcpy(blk + 2, &zero, 2u);
    page0_write(270u, blk, 6u);
    ems::engine::timing_light_advance_x10 = 100;
}

void test_install_output_test_over_envelope(void) {
    section("install: output test reachable from TunerStudio (envelope 'T')");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    const uint8_t enter[5] = {'T', 0x01u, 0x00u, 0x5Au, 0xA5u};
    EnvResp r = env_txn(enter, 5u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u && r.len == 1u && r.data[0] == 0x00u,
               "ENTER -> ACK in envelope");
    CHECK_TRUE(ems::engine::output_test_active(), "output test active");
    const uint8_t fire[5] = {'T', 0x10u, 0x00u, 0xE8u, 0x03u};  // injector 1, 1000 us
    r = env_txn(fire, 5u);
    CHECK_TRUE(r.frame_ok && r.len == 1u && r.data[0] == 0x00u, "FIRE_INJ 1 -> ACK");
    const uint8_t status[5] = {'T', 0x03u, 0u, 0u, 0u};
    r = env_txn(status, 5u);
    CHECK_TRUE(r.frame_ok && r.len == 4u && r.data[0] == 1u, "STATUS -> 4 bytes, active");
    const uint8_t exit_cmd[5] = {'T', 0x00u, 0u, 0u, 0u};
    r = env_txn(exit_cmd, 5u);
    CHECK_TRUE(r.len == 1u && r.data[0] == 0x00u && !ems::engine::output_test_active(),
               "EXIT -> ACK, inactive");
}

void test_page0_rewrite_is_identity(void) {
    section("page0: writing back the page unchanged changes nothing");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    uint8_t before[512];
    for (uint16_t off = 0u; off < 512u; off += 32u) {
        const EnvResp r = page0_read(off, 32u);
        std::memcpy(before + off, r.data, 32u);
    }
    for (uint16_t off = 0u; off < 512u; off += 32u) {
        page0_write(off, before + off, 32u);
    }
    int diffs = 0;
    for (uint16_t off = 0u; off < 512u; off += 32u) {
        const EnvResp r = page0_read(off, 32u);
        for (uint16_t i = 0u; i < 32u; ++i) {
            if (r.data[i] != before[off + i]) {
                if (diffs < 12) {
                    std::printf("    byte %u: %u -> %u\n", off + i, before[off + i], r.data[i]);
                }
                ++diffs;
            }
        }
    }
    CHECK_EQ(diffs, 0, "page0 round trip is the identity");
}

void test_page0_survives_reboot(void) {
    section("page0: what is burned comes back after a reboot (boot uses the protocol apply)");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    // Distinct values in fields across the whole page.
    const uint8_t s_mwe = ems::engine::map_window_enable;
    const uint16_t s_mwo = ems::engine::map_window_open_deg;
    const uint16_t s_kp = ems::engine::stft_kp_x100;
    const uint16_t s_tps = ems::engine::decel_cut_tps_threshold_x10;
    const int16_t s_fine = ems::engine::trigger_fine_x10;
    const uint16_t s_ramp = ems::engine::decel_cut_ramp_ms;
    const uint16_t s_drop = ems::engine::fuel_pw_drop_max_us;
    const uint8_t s_ovr = ems::engine::overrun_spark_retard_deg;
    ems::engine::map_window_enable = 1u;
    ems::engine::map_window_open_deg = 123u;
    ems::engine::stft_kp_x100 = 77u;
    ems::engine::decel_cut_tps_threshold_x10 = 15u;
    ems::engine::trigger_fine_x10 = -7;
    ems::engine::timing_light_enable = 1u;
    ems::engine::decel_cut_ramp_ms = 345u;
    ems::engine::fuel_pw_drop_max_us = 321u;
    ems::engine::overrun_spark_retard_deg = 9u;

    uint8_t flash[512];
    for (uint16_t off = 0u; off < 512u; off += 32u) {
        const EnvResp r = page0_read(off, 32u);
        std::memcpy(flash + off, r.data, 32u);
    }
    // "Power cycle": globals back to other values, then boot applies flash.
    ems::engine::map_window_enable = 0u;
    ems::engine::map_window_open_deg = 0u;
    ems::engine::stft_kp_x100 = 1u;
    ems::engine::decel_cut_tps_threshold_x10 = 1u;
    ems::engine::trigger_fine_x10 = 0;
    ems::engine::decel_cut_ramp_ms = 0u;
    ems::engine::fuel_pw_drop_max_us = 0u;
    ems::engine::overrun_spark_retard_deg = 0u;
    ems::app::ui_boot_apply_page0(flash, sizeof(flash));
    CHECK_EQ(ems::engine::map_window_enable, 1u, "MAP window enable (264) restored");
    CHECK_EQ(ems::engine::map_window_open_deg, 123u, "MAP window open (266) restored");
    CHECK_EQ(ems::engine::stft_kp_x100, 77u, "STFT Kp (140) restored");
    CHECK_EQ(ems::engine::decel_cut_tps_threshold_x10, 15u, "DFCO TPS (88) restored");
    CHECK_EQ(ems::engine::trigger_fine_x10, -7, "trigger fine (274) restored");
    CHECK_EQ(ems::engine::decel_cut_ramp_ms, 345u, "DFCO ramp (259) restored");
    CHECK_EQ(ems::engine::fuel_pw_drop_max_us, 321u, "PW fall limit (331) restored");
    CHECK_EQ(ems::engine::overrun_spark_retard_deg, 9u, "overrun retard (333) restored");
    CHECK_EQ(ems::engine::timing_light_enable, 0u, "timing light always off after boot");

    ems::engine::map_window_enable = s_mwe;
    ems::engine::map_window_open_deg = s_mwo;
    ems::engine::stft_kp_x100 = s_kp;
    ems::engine::decel_cut_tps_threshold_x10 = s_tps;
    ems::engine::trigger_fine_x10 = s_fine;
    ems::engine::decel_cut_ramp_ms = s_ramp;
    ems::engine::fuel_pw_drop_max_us = s_drop;
    ems::engine::overrun_spark_retard_deg = s_ovr;
    ems::app::ui_test_reset();
}

void test_table_burn_persists_layout(void) {
    section("burn: a table burned before page 0 still loads after power-up");
    ckp_test_reset(); g_ckp_cap = 0u;
    ems::app::ui_test_reset();
    ems::hal::nvm_test_reset();  // blank flash: page 0 never burned
    const uint8_t burn_ve[2] = {'b', 0x01u};
    const EnvResp r = env_txn(burn_ve, 2u);
    CHECK_TRUE(r.frame_ok && r.code == 0x00u, "'b' page 1 (VE) OK");
    uint8_t p0[ems::engine::kCalLayoutVersionOffset + 1u] = {};
    ems::hal::nvm_load_calibration(0u, p0, sizeof(p0));
    CHECK_EQ(p0[ems::engine::kCalLayoutVersionOffset], ems::engine::kCalLayoutVersion,
             "page 0 layout version written too (boot will load the VE table)");
}

void test_ui_chip_idcode(void) {
    section("protocolo legado: 'i' devolve DBGMCU_IDCODE (4 bytes LE)");
    ems::app::ui_test_reset();
    uint8_t buf[8] = {};
    const uint8_t cmd = 'i';
    ui_feed(&cmd, 1u);
    const uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 4u, "'i' → 4 bytes");
    const uint32_t id = static_cast<uint32_t>(buf[0]) | (static_cast<uint32_t>(buf[1]) << 8u) |
                        (static_cast<uint32_t>(buf[2]) << 16u) | (static_cast<uint32_t>(buf[3]) << 24u);
    CHECK_EQ(id, chip_idcode(), "bytes = chip_idcode() em little-endian");
    CHECK_EQ(id & 0xFFFu, 0x484u, "DEV_ID (host mock) = 0x484 (H562/563/573)");
    CHECK_EQ(id >> 16u, 0x1007u, "REV_ID (host mock) = 0x1007 (Rev X, RM0481)");
}

void test_nvm_scratch_slot(void) {
    section("nvm scratch: próximo slot livre (operação sacrificial do boot)");
    using ems::hal::nvm_scratch_next_slot;
    using ems::hal::kNvmScratchSlotBytes;
    constexpr uint32_t kBytes = 8192u;
    static uint8_t sec[kBytes];

    std::memset(sec, 0xFF, sizeof(sec));
    CHECK_EQ(nvm_scratch_next_slot(sec, kBytes), 0, "setor apagado → slot 0");

    sec[0] = 'S';
    CHECK_EQ(nvm_scratch_next_slot(sec, kBytes), 1, "slot 0 usado → slot 1");

    std::memset(sec, 0xFF, sizeof(sec));
    for (uint32_t s = 0u; s < 5u; ++s) { sec[s * kNvmScratchSlotBytes] = 'S'; }
    CHECK_EQ(nvm_scratch_next_slot(sec, kBytes), 5, "5 slots usados → slot 5");

    // slot interrompido no meio (só o último byte gravado): é pulado, nunca reusado
    std::memset(sec, 0xFF, sizeof(sec));
    sec[2u * kNvmScratchSlotBytes + 15u] = 0x00u;
    CHECK_EQ(nvm_scratch_next_slot(sec, kBytes), 3, "slot 2 parcial → próximo é o 3");

    // buraco: um slot livre antes de um usado não é reaproveitado (sempre depois do último)
    std::memset(sec, 0xFF, sizeof(sec));
    sec[0] = 'S';
    sec[4u * kNvmScratchSlotBytes] = 'S';
    CHECK_EQ(nvm_scratch_next_slot(sec, kBytes), 5, "buraco ignorado → depois do último usado");

    // setor cheio → -1 (o chamador apaga pelo caminho normal)
    std::memset(sec, 0x00, sizeof(sec));
    CHECK_EQ(nvm_scratch_next_slot(sec, kBytes), -1, "setor cheio → -1");
    std::memset(sec, 0xFF, sizeof(sec));
    sec[(kBytes / kNvmScratchSlotBytes - 1u) * kNvmScratchSlotBytes] = 'S';
    CHECK_EQ(nvm_scratch_next_slot(sec, kBytes), -1, "último slot usado → -1");
}

void test_ui_boot_op_diag(void) {
    section("protocolo legado: 'j' devolve o diagnóstico da operação sacrificial do boot");
    ems::app::ui_test_reset();
    uint8_t buf[32] = {};
    const uint8_t cmd = 'j';

    ems::hal::nvm_boot_first_op(false);  // reset não foi power-on: não roda
    ui_feed(&cmd, 1u);
    uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 14u, "'j' → 14 bytes");
    CHECK_EQ(buf[0], 0u, "power_on=false → ran = 0");

    ems::hal::nvm_boot_first_op(true);   // mock: 1ª = 130 us, 2ª = 12 us, slot 7
    ui_feed(&cmd, 1u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 14u, "'j' (power-on) → 14 bytes");
    CHECK_EQ(buf[0], 1u, "ran = 1");
    CHECK_EQ(buf[2], 0u, "status = ok");
    const uint32_t first  = static_cast<uint32_t>(buf[4]) | (static_cast<uint32_t>(buf[5]) << 8u);
    const uint32_t second = static_cast<uint32_t>(buf[8]) | (static_cast<uint32_t>(buf[9]) << 8u);
    CHECK_EQ(first, 130u, "first_us (LE)");
    CHECK_EQ(second, 12u, "second_us (LE)");
    CHECK_EQ(static_cast<uint32_t>(buf[12]) | (static_cast<uint32_t>(buf[13]) << 8u), 7u, "slot (LE)");
}

// Contadores da ISR do CKP (definidos em drv/ckp.cpp; o teste os preenche para checar o layout de 'k').
namespace ems::drv {
extern volatile uint32_t g_dbg_isr_max_ticks;
extern volatile uint32_t g_dbg_isr_last_ticks;
extern volatile uint32_t g_dbg_isr_gap_max_ticks;
extern volatile uint32_t g_dbg_isr_gap_last_ticks;
}  // namespace ems::drv

void test_ui_adc_raw(void) {
    section("protocolo legado: 'm' devolve o ADC bruto dos 8 canais primários (u16 LE)");
    ems::app::ui_test_reset();
    for (uint8_t ch = 0u; ch < 8u; ++ch) {
        ems::hal::adc_test_set_raw_primary(static_cast<ems::hal::AdcPrimaryChannel>(ch),
                                 static_cast<uint16_t>(0x0123u + ch * 0x0101u));
    }
    uint8_t buf[32] = {};
    const uint8_t m = 'm';
    ui_feed(&m, 1u);
    const uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 16u, "'m' → 16 bytes (8 x u16)");
    for (uint8_t ch = 0u; ch < 8u; ++ch) {
        const uint16_t v = static_cast<uint16_t>(buf[ch * 2u] | (buf[ch * 2u + 1u] << 8u));
        CHECK_EQ(v, static_cast<uint16_t>(0x0123u + ch * 0x0101u), "canal na ordem de AdcPrimaryChannel");
    }
}

void test_ui_adc_regs(void) {
    section("protocolo legado: 'n' devolve os registradores do ADC1/GPIOA (8 x u32 LE)");
    ems::app::ui_test_reset();
    uint8_t buf[64] = {};
    const uint8_t n = 'n';
    ui_feed(&n, 1u);
    const uint16_t len = ui_drain(buf, sizeof(buf));
    CHECK_EQ(len, 32u, "'n' → 32 bytes (8 x u32)");
    const ems::hal::AdcRegDiag r = ems::hal::adc_reg_diag();
    auto u32 = [&](uint8_t i) {
        return static_cast<uint32_t>(buf[i * 4u]) | (static_cast<uint32_t>(buf[i * 4u + 1u]) << 8u) |
               (static_cast<uint32_t>(buf[i * 4u + 2u]) << 16u) | (static_cast<uint32_t>(buf[i * 4u + 3u]) << 24u);
    };
    CHECK_EQ(u32(0), r.gpioa_moder, "GPIOA_MODER na palavra 0");
    CHECK_EQ(u32(1), r.adc1_difsel, "ADC1_DIFSEL na palavra 1");
    CHECK_EQ(u32(2), r.adc1_sqr1, "ADC1_SQR1 na palavra 2");
    CHECK_EQ(u32(7), r.adc1_isr, "ADC1_ISR na palavra 7");
}

void test_ui_cs_prof(void) {
    section("protocolo legado: 'p' devolve o perfil das seções críticas, 'l' zera");
    ems::app::ui_test_reset();
    uint8_t buf[64] = {};
    auto u32 = [&](uint8_t off) {
        return static_cast<uint32_t>(buf[off]) | (static_cast<uint32_t>(buf[off + 1u]) << 8u) |
               (static_cast<uint32_t>(buf[off + 2u]) << 16u) | (static_cast<uint32_t>(buf[off + 3u]) << 24u);
    };
    ems::hal::g_cs_prof_max_cycles[0] = 0x0001'2345u;   // > 16 bit: confere os 4 bytes
    ems::hal::g_cs_prof_max_pc[0] = 0x0800'1234u;
    ems::hal::g_cs_prof_count[0] = 77u;
    ems::hal::g_cs_prof_max_cycles[1] = 9u;
    ems::hal::g_cs_prof_max_pc[1] = 0x0800'5678u;
    ems::hal::g_cs_prof_count[1] = 3u;

    const uint8_t p = 'p';
    ui_feed(&p, 1u);
    uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 25u, "'p' → 25 bytes (1 + 2 x 3 x u32)");
    CHECK_EQ(buf[0], 0u, "host: perfil desligado (EMS_CS_PROF=0)");
    CHECK_EQ(u32(1), 0x0001'2345u, "balde 0 max_cycles");
    CHECK_EQ(u32(5), 0x0800'1234u, "balde 0 max_pc");
    CHECK_EQ(u32(9), 77u, "balde 0 count");
    CHECK_EQ(u32(13), 9u, "balde 1 max_cycles");
    CHECK_EQ(u32(17), 0x0800'5678u, "balde 1 max_pc");
    CHECK_EQ(u32(21), 3u, "balde 1 count");

    const uint8_t l = 'l';
    ui_feed(&l, 1u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 1u, "'l' → 1 byte de ACK");
    ui_feed(&p, 1u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 25u, "'p' depois do reset → 25 bytes");
    CHECK_EQ(u32(1), 0u, "'l' zera max_cycles do balde 0");
    CHECK_EQ(u32(9), 0u, "'l' zera count do balde 0");
    CHECK_EQ(u32(21), 0u, "'l' zera count do balde 1");
}

void test_ui_isr_diag(void) {
    section("protocolo legado: 'k' devolve latência da ISR do CKP + ICACHE, 'l' zera os máximos");
    ems::app::ui_test_reset();
    uint8_t buf[64] = {};
    auto u32 = [&](uint8_t i) {
        return static_cast<uint32_t>(buf[i * 4u]) | (static_cast<uint32_t>(buf[i * 4u + 1u]) << 8u) |
               (static_cast<uint32_t>(buf[i * 4u + 2u]) << 16u) | (static_cast<uint32_t>(buf[i * 4u + 3u]) << 24u);
    };

    ems::drv::g_dbg_isr_max_ticks = 1234u;
    ems::drv::g_dbg_isr_last_ticks = 100u;
    ems::drv::g_dbg_isr_gap_max_ticks = 0x0001'5678u;   // > 16 bit: confere os 4 bytes
    ems::drv::g_dbg_isr_gap_last_ticks = 200u;

    const uint8_t k = 'k';
    ui_feed(&k, 1u);
    uint16_t n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 41u, "'k' → 41 bytes (6 x u32 + 1 + 4 x u32)");
    CHECK_EQ(u32(0), 1234u, "tooth_max");
    CHECK_EQ(u32(1), 100u, "tooth_last");
    CHECK_EQ(u32(2), 0x0001'5678u, "gap_max (u32 LE)");
    CHECK_EQ(u32(3), 200u, "gap_last");
    CHECK_EQ(u32(4), 1000u, "icache_hits (mock do host)");
    CHECK_EQ(u32(5), 7u, "icache_misses (mock do host)");
    CHECK_EQ(buf[24], 1u, "icache ligado");
    // A partir do byte 25: rebuild_max, rebuild_last, arm0_max, arm0_last (os mesmos do acessor do scheduler).
    uint32_t gap[4] = {};
    ecu_sched_gap_diag(gap);
    CHECK_EQ(static_cast<uint32_t>(buf[25]) | (static_cast<uint32_t>(buf[26]) << 8u) |
             (static_cast<uint32_t>(buf[27]) << 16u) | (static_cast<uint32_t>(buf[28]) << 24u),
             gap[0], "rebuild_max (u32 LE, byte 25)");
    CHECK_EQ(static_cast<uint32_t>(buf[37]) | (static_cast<uint32_t>(buf[38]) << 8u) |
             (static_cast<uint32_t>(buf[39]) << 16u) | (static_cast<uint32_t>(buf[40]) << 24u),
             gap[3], "arm0_last (u32 LE, byte 37)");

    // 'l' zera só os máximos; os 'last' seguem como estavam.
    const uint8_t l = 'l';
    const uint32_t resets0 = host_icache_monitor_resets();
    ui_feed(&l, 1u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 1u, "'l' → 1 byte de ACK");
    CHECK_EQ(host_icache_monitor_resets(), resets0 + 1u, "'l' também zera os monitores do ICACHE");
    ui_feed(&k, 1u);
    n = ui_drain(buf, sizeof(buf));
    CHECK_EQ(n, 41u, "'k' depois do reset → 41 bytes");
    ecu_sched_gap_diag(gap);
    CHECK_EQ(gap[0], 0u, "rebuild_max zerado");
    CHECK_EQ(gap[2], 0u, "arm0_max zerado");
    CHECK_EQ(u32(0), 0u, "tooth_max zerado");
    CHECK_EQ(u32(2), 0u, "gap_max zerado");
    CHECK_EQ(u32(1), 100u, "tooth_last preservado");
    CHECK_EQ(u32(3), 200u, "gap_last preservado");

    ems::drv::g_dbg_isr_last_ticks = 0u;
    ems::drv::g_dbg_isr_gap_last_ticks = 0u;
}
