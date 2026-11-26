/**
 * @file app/nvm_boot.cpp
 * Boot-time NVM → RAM calibration loaders (relocated from main_stm32.cpp).
 */
#include "app/nvm_boot.h"
#include "app/ui_protocol_internal.h"

#include <cstring>

#include "engine/calibration.h"
#include "engine/constants.h"
#include "engine/engine_config.h"
#include "engine/fuel_calc.h"
#include "engine/etb_control.h"
#include "engine/table3d.h"
#include "hal/flash.h"

namespace ems::app {

bool page_range_is_zero(const uint8_t* data, uint16_t off, uint16_t len) noexcept {
    for (uint16_t i = 0u; i < len; ++i) {
        if (data[off + i] != 0u) {
            return false;
        }
    }
    return true;
}

bool page_range_is_erased(const uint8_t* data, uint16_t off, uint16_t len) noexcept {
    for (uint16_t i = 0u; i < len; ++i) {
        if (data[off + i] != 0xFFu) { return false; }
    }
    return true;
}

bool page_is_erased(const uint8_t* data, uint16_t len) noexcept {
    return page_range_is_erased(data, 0u, len);
}

bool page_is_blank(const uint8_t* data, uint16_t len) noexcept {
    return page_range_is_erased(data, 0u, len) || page_range_is_zero(data, 0u, len);
}

// BUG (encontrado 2026-07-10): burn_page_to_flash grava VE/Spark/Lambda
// (páginas 1/2/4, índices internos 1/2/3) correctamente, mas nunca havia
// loader correspondente aqui — reset_pages() (ui_protocol.cpp) copia
// SEMPRE ve_table/spark_table/lambda_target_table_x1000 (defaults de
// compilação, nunca actualizados a partir da flash) para os buffers da UI
// no boot, apagando silenciosamente qualquer tabela editada e gravada.
void load_ve_table_from_nvm() noexcept {
    alignas(4) uint8_t page[sizeof(ems::engine::ve_table)] = {};
    if (!ems::hal::nvm_load_calibration(1u, page, sizeof(page)) ||
        page_is_blank(page, sizeof(page))) {
        return;  // apagada (0xFF) ou toda zero → tabela default de compilação
    }
    std::memcpy(ems::engine::ve_table, page, sizeof(ems::engine::ve_table));
}

void load_spark_table_from_nvm() noexcept {
    alignas(4) uint8_t page[sizeof(ems::engine::spark_table)] = {};
    if (!ems::hal::nvm_load_calibration(2u, page, sizeof(page)) ||
        page_is_blank(page, sizeof(page))) {
        return;
    }
    std::memcpy(ems::engine::spark_table, page, sizeof(ems::engine::spark_table));
}

void load_lambda_target_table_from_nvm() noexcept {
    alignas(4) uint8_t page[sizeof(ems::engine::lambda_target_table_x1000)] = {};
    if (!ems::hal::nvm_load_calibration(3u, page, sizeof(page)) ||
        page_is_blank(page, sizeof(page))) {
        return;
    }
    std::memcpy(ems::engine::lambda_target_table_x1000, page,
                sizeof(ems::engine::lambda_target_table_x1000));
}

// Pre-T_ref/T compile-time IAT table approximated 1/T. Loading it on top of
// corr_iat_density_q8 would double-count density (~18% extra fuel at −20 °C).
static bool iat_corr_is_legacy_density_shape(const uint16_t* tbl) noexcept {
    static constexpr uint16_t kLegacy[ems::engine::kCorrectionTableSize] = {
        272u, 264u, 256u, 256u, 264u, 272u, 280u, 288u
    };
    for (uint8_t i = 0u; i < ems::engine::kCorrectionTableSize; ++i) {
        if (tbl[i] != kLegacy[i]) {
            return false;
        }
    }
    return true;
}

// Um slot gravado com zeros tem CRC válido e não é "apagado" (0xFF): sem estas checagens ele
// sobrescrevia os padrões de compilação. Eixo zerado/não crescente ou fator/dead-time/dwell = 0 é
// inválido (kCorrMinQ8 limitava o PW a 1/16 e o dead time ficava 0), então o bloco é ignorado.
static bool axis_i16_is_increasing(const uint8_t* data, uint8_t n) noexcept {
    int16_t prev = 0;
    for (uint8_t i = 0u; i < n; ++i) {
        int16_t v = 0;
        std::memcpy(&v, data + 2u * i, 2u);
        if (i != 0u && v <= prev) { return false; }
        prev = v;
    }
    return true;
}

static bool axis_u16_is_increasing(const uint8_t* data, uint8_t n) noexcept {
    uint16_t prev = 0u;
    for (uint8_t i = 0u; i < n; ++i) {
        uint16_t v = 0u;
        std::memcpy(&v, data + 2u * i, 2u);
        if (i != 0u && v <= prev) { return false; }
        prev = v;
    }
    return true;
}

static bool axis_u32_is_increasing(const uint8_t* data, uint8_t n) noexcept {
    uint32_t prev = 0u;
    for (uint8_t i = 0u; i < n; ++i) {
        uint32_t v = 0u;
        std::memcpy(&v, data + 4u * i, 4u);
        if (i != 0u && v <= prev) { return false; }
        prev = v;
    }
    return true;
}

static bool u16_values_are_nonzero(const uint8_t* data, uint8_t n) noexcept {
    for (uint8_t i = 0u; i < n; ++i) {
        uint16_t v = 0u;
        std::memcpy(&v, data + 2u * i, 2u);
        if (v == 0u) { return false; }
    }
    return true;
}

void load_corr_calibration_from_nvm() noexcept {
    alignas(4) uint8_t page[256] = {};
    if (!ems::hal::nvm_load_calibration(4u, page, sizeof(page)) ||
        page_is_erased(page, sizeof(page))) {
        return;
    }

    const uint8_t* p = page;
    const uint8_t kN = static_cast<uint8_t>(ems::engine::kCorrectionTableSize);
    // Cada bloco é validado sozinho: um bloco inválido mantém o padrão e não derruba os outros.
    if (axis_i16_is_increasing(p + 0, kN) && u16_values_are_nonzero(p + 16, kN)) {
        std::memcpy(ems::engine::clt_corr_axis_x10,          p +   0, 16u);
        std::memcpy(ems::engine::clt_corr_x256,              p +  16, 16u);
    }
    // FUEL-10: par eixo+valores atómico — antes o eixo era aplicado mesmo quando os
    // valores eram rejeitados (zero/legacy), deixando os valores default a indexar
    // temperaturas diferentes. Agora aplica ambos ou nenhum (como os blocos vizinhos).
    {
        uint16_t iat_loaded[ems::engine::kCorrectionTableSize] = {};
        std::memcpy(iat_loaded, p + 48, 16u);
        if (axis_i16_is_increasing(p + 32, kN) &&
            u16_values_are_nonzero(p + 48, kN) && !iat_corr_is_legacy_density_shape(iat_loaded)) {
            std::memcpy(ems::engine::iat_corr_axis_x10, p + 32, 16u);
            std::memcpy(ems::engine::iat_corr_x256, iat_loaded, 16u);
        }
    }
    if (axis_u16_is_increasing(p + 96, kN) && u16_values_are_nonzero(p + 112, kN)) {
        std::memcpy(ems::engine::vbatt_corr_axis_mv,         p +  96, 16u);
        std::memcpy(ems::engine::injector_dead_time_us,      p + 112, 16u);
    }
    if (axis_i16_is_increasing(p + 128, kN) && u16_values_are_nonzero(p + 144, kN)) {
        std::memcpy(ems::engine::ae_clt_corr_axis_x10,       p + 128, 16u);
        std::memcpy(ems::engine::ae_clt_sens,                p + 144, 16u);
    }
    if (axis_u16_is_increasing(p + 160, kN) && u16_values_are_nonzero(p + 176, kN)) {
        std::memcpy(ems::engine::dwell_vbatt_axis_mv,        p + 160, 16u);
        std::memcpy(ems::engine::dwell_ms_x10_table,         p + 176, 16u);
    }
    if (axis_u32_is_increasing(p + 192, ems::engine::kLambdaDelayTableSize) &&
        axis_u32_is_increasing(p + 204, ems::engine::kLambdaDelayTableSize) &&
        u16_values_are_nonzero(p + 216, 9u)) {
        std::memcpy(ems::engine::lambda_delay_rpm_axis_x10,  p + 192, 12u);
        std::memcpy(ems::engine::lambda_delay_load_axis_bar_x100, p + 204, 12u);
        std::memcpy(ems::engine::lambda_delay_ms_table,      p + 216, 18u);
    }
    if (!page_range_is_zero(page, 234u, 6u)) {
        std::memcpy(&ems::engine::ae_tpsdot_threshold_x10, p + 234, 2u);
        {
            uint16_t taper_raw = 0u;
            std::memcpy(&taper_raw, p + 236, 2u);
            ems::engine::fuel_ae_apply_taper_raw(taper_raw);
        }
        std::memcpy(&ems::engine::ae_max_pw_us,            p + 238, 2u);
    }
    if (page_range_is_zero(page, 240u, 16u)) {
        return;
    }
    std::memcpy(&ems::engine::idle_spark_tps_max_x10,             p + 240, 2u);
    std::memcpy(&ems::engine::idle_spark_map_max_bar_x100,             p + 242, 2u);
    std::memcpy(&ems::engine::idle_spark_rpm_min_x10,             p + 244, 2u);
    std::memcpy(&ems::engine::idle_spark_window_above_target_x10, p + 246, 2u);
    std::memcpy(&ems::engine::idle_spark_deadband_rpm_x10,        p + 248, 2u);
    std::memcpy(&ems::engine::idle_spark_rpm_per_deg_x10,         p + 250, 2u);
    std::memcpy(&ems::engine::idle_spark_retard_limit_deg,        p + 252, 2u);
    std::memcpy(&ems::engine::idle_spark_advance_limit_deg,       p + 254, 2u);
}

void load_dwell2d_calibration_from_nvm() noexcept {
    alignas(4) uint8_t page[32] = {};
    if (!ems::hal::nvm_load_calibration(6u, page, sizeof(page)) ||
        page_is_erased(page, 16u)) {
        return;  // sem page 6 → mantém valores default (factor 1.0× a 4000 RPM)
    }
    // Eixo crescente e fator ≠ 0: um slot de zeros (CRC válido) deixava o dwell em 0.
    if (axis_u16_is_increasing(page + 0, 4u) && u16_values_are_nonzero(page + 8, 4u)) {
        std::memcpy(ems::engine::dwell_rpm_axis_rpm,  page + 0,  8u);
        std::memcpy(ems::engine::dwell_rpm_factor_q8, page + 8,  8u);
    }
    // Spark-skip (16-18): era gravado no burn mas nunca carregado — voltava a 0 (desligado) a
    // cada partida. Blob antigo (sem esses bytes) vem apagado: mantém o default.
    if (!page_range_is_erased(page, 16u, 3u)) {
        std::memcpy(&ems::engine::spark_skip_window_rpm_x10, page + 16, 2u);
        ems::engine::spark_skip_max_q8 = page[18];
    }
}

void load_boost_map_from_nvm() noexcept {
    alignas(4) uint8_t page[112] = {};
    if (!ems::hal::nvm_load_calibration(8u, page, sizeof(page)) ||
        page_is_erased(page, sizeof(page)) ||
        page_range_is_zero(page, 0u, sizeof(page))) {   // slot de zeros (CRC válido) ≠ calibração
        return;
    }
    std::memcpy(ems::engine::boost_target_bar_x1000, page,
                sizeof(ems::engine::boost_target_bar_x1000));
    // SEG-1: teto são por célula, igual ao apply da UI (página 0x09).
    for (auto& row : ems::engine::boost_target_bar_x1000) {
        for (auto& v : row) {
            if (v > ems::engine::kBoostTargetMaxBarX1000) {
                v = ems::engine::kBoostTargetMaxBarX1000;
            }
        }
    }
}

void load_table_axes_from_nvm() noexcept {
    // Mesmo layout que o burn grava (g_page11_axes): RPM[N] seguido de carga[N], u16 cada.
    // Antes o loader lia 64 B / 2×32 B (resquício dos eixos 16): com N=20 os 4 últimos nós
    // vinham zerados, table_axes_set rejeitava e os eixos gravados nunca voltavam no boot.
    constexpr uint16_t kAxisBytes = static_cast<uint16_t>(2u * ems::engine::kTableAxisSize);
    alignas(4) uint8_t page[2u * kAxisBytes] = {};
    if (!ems::hal::nvm_load_calibration(9u, page, sizeof(page)) ||
        page_is_erased(page, sizeof(page))) {
        return;  // flash apagada → eixos default de compilação
    }
    uint16_t rpm[ems::engine::kTableAxisSize] = {};
    uint16_t load[ems::engine::kTableAxisSize] = {};
    std::memcpy(rpm,  page,             kAxisBytes);
    std::memcpy(load, page + kAxisBytes, kAxisBytes);
    // table_axes_set valida monotonicidade — conteúdo corrompido é rejeitado
    // e os defaults de compilação permanecem.
    (void)ems::engine::table_axes_set(rpm, load);
}

void load_pedal_map_from_nvm() noexcept {
    alignas(4) uint8_t page[80] = {};
    if (!ems::hal::nvm_load_calibration(7u, page, sizeof(page)) ||
        page_is_erased(page, sizeof(page)) ||
        page_range_is_zero(page, 0u, sizeof(page))) {
        // Apagada ou toda zero (CRC válido, mas pedal 0 % → borboleta nunca abre): defaults de compilação.
        return;
    }
    // SEG-5: valida antes de aplicar — blob com CRC válido mas não monotónico
    // (ou com map[0]>0) não pode abrir a borboleta com pedal zero.
    uint16_t map[4][10] = {};
    std::memcpy(map, page, sizeof(map));
    if (!ems::engine::pedal_map_sanitize(map)) {
        return;
    }
    std::memcpy(ems::engine::etb_pedal_map, map, sizeof(map));
}

void load_xtau_calibration_from_nvm() noexcept {
    alignas(4) uint8_t page[116] = {};
    if (!ems::hal::nvm_load_calibration(5u, page, sizeof(page)) ||
        page_is_erased(page, sizeof(page)) ||
        page_range_is_zero(page, 0u, 48u)) {
        return;
    }

    const uint8_t* p = page;
    std::memcpy(ems::engine::xtau_clt_axis_x10,  p +  0, 16u);
    std::memcpy(ems::engine::xtau_x_fraction_q8, p + 16, 16u);
    std::memcpy(ems::engine::xtau_tau_cycles,    p + 32, 16u);
    if (!page_range_is_zero(page, 48u, 16u)) {
        std::memcpy(ems::engine::ae_tpsdot_axis_x10, p + 48, 8u);
        std::memcpy(ems::engine::ae_pw_adder_us,     p + 56, 8u);
    }
    if (!page_range_is_zero(page, 64u, 12u) &&
        !page_range_is_erased(page, 64u, 12u)) {
        std::memcpy(&ems::engine::crank_enter_rpm_x10,   p + 64, 2u);
        std::memcpy(&ems::engine::crank_exit_rpm_x10,    p + 66, 2u);
        std::memcpy(&ems::engine::crank_spark_deg,       p + 68, 2u);
        // SEG-6: sanitize no load — o caminho de crank não passa pelo clamp do módulo.
        if (ems::engine::crank_spark_deg < ems::engine::kCrankSparkMinDeg) {
            ems::engine::crank_spark_deg = ems::engine::kCrankSparkMinDeg;
        }
        if (ems::engine::crank_spark_deg > ems::engine::kCrankSparkMaxDeg) {
            ems::engine::crank_spark_deg = ems::engine::kCrankSparkMaxDeg;
        }
        std::memcpy(&ems::engine::crank_min_pw_us,       p + 70, 2u);
        std::memcpy(&ems::engine::crank_prime_tooth,     p + 72, 2u);
        std::memcpy(&ems::engine::crank_prime_max_pw_us, p + 74, 2u);
    }
    // Pulso pequeno do injetor (76-78): idem, gravado mas nunca carregado.
    if (!page_range_is_erased(page, 76u, 3u)) {
        std::memcpy(&ems::engine::inj_small_pulse_break_us, p + 76, 2u);
        ems::engine::inj_small_pulse_rate_q8 = p[78];
    }
    // Tabela EOI 2D (79-114, RPM×CLT). Blob antigo (page6 tinha só 80
    // bytes) deixa o byte 79 como pad gravado 0x00, enquanto 80-114 fica
    // apagado (0xFF). Guard só sobre 80-114: se a cauda está toda
    // apagada, a página nunca foi gravada com a tabela 2D — mantém os
    // defaults de compilação. Não bump de kCalLayoutVersion (não é magic v6).
    if (!page_range_is_erased(page, 80u, 35u)) {
        std::memcpy(ems::engine::eoi_rpm_axis_x10, p + 79, 12u);
        std::memcpy(ems::engine::eoi_clt_axis_x10, p + 91, 6u);
        std::memcpy(ems::engine::eoi_table_deg,    p + 97, 18u);
    }
}


// Calibração dos sensores (slot 10): curvas NTC de CLT/IAT e escala de pressão. Página ausente, apagada/zerada ou curva inválida (a validação
// é do sensors_set_ntc_curves) mantém a reta padrão. Independe do gate de layout: é uma página nova.
void load_ntc_curves_from_nvm() noexcept {
    alignas(4) uint8_t page[ui_detail::kSensorCalPageBytes] = {};
    if (!ems::hal::nvm_load_calibration(10u, page, sizeof(page)) ||
        page_is_blank(page, sizeof(page))) {
        return;
    }
    int16_t clt[ems::drv::kNtcCurvePoints];
    int16_t iat[ems::drv::kNtcCurvePoints];
    std::memcpy(clt, page, sizeof(clt));
    std::memcpy(iat, page + sizeof(clt), sizeof(iat));
    // Curvas e pressão são independentes: um bloco inválido não impede o outro.
    (void)ems::drv::sensors_set_ntc_curves(clt, iat);
    (void)ui_detail::sensor_cal_apply_pressure(page);
}

void nvm_boot_load_tables(bool cal_layout_ok) noexcept {
    // Preserve exact former main_stm32 call order and layout gating.
    if (cal_layout_ok) {
        load_ve_table_from_nvm();
        load_spark_table_from_nvm();
        load_lambda_target_table_from_nvm();
    }
    load_corr_calibration_from_nvm();
    load_xtau_calibration_from_nvm();
    load_dwell2d_calibration_from_nvm();
    load_pedal_map_from_nvm();
    load_boost_map_from_nvm();
    load_ntc_curves_from_nvm();
    if (cal_layout_ok) {
        load_table_axes_from_nvm();
    }
    // Páginas legadas (sem rodapé de CRC) ou corrompidas passam pelo carregador sem validação:
    // limita os escalares de risco antes de o motor usá-los.
    (void)ui_detail::sanitize_applied_calibration();
}

}  // namespace ems::app
