#include "engine/sensors_diag.h"

#include "drv/ckp.h"
#include "drv/sensors.h"
#include "engine/diagnostic_manager.h"
#include "hal/adc.h"

namespace ems::engine {

void sensors_diag_poll() noexcept {
    const bool adc_failed = ems::hal::adc_recovery_failed();
    const bool adc_recovering = ems::hal::adc_is_recovering();

    // ADC: CRITICAL se esgotou as tentativas (fica preso até o reset, decisão de 2026-10-22 em
    // docs/protection_system.md); WARNING enquanto recupera. Recuperou: limpa só o WARNING
    // (clear_fault_if_not_critical nunca remove o CRITICAL).
    if (adc_failed) {
        DiagnosticManager::report_fault(DiagnosticCode::ADC_RECOVERY_FAILED, FaultSeverity::CRITICAL,
                                        static_cast<uint16_t>(ems::hal::adc_get_timeout_count()),
                                        static_cast<uint16_t>(ems::hal::adc_get_recovery_retries()));
    } else if (adc_recovering) {
        // ADC_RECOVERY_IN_PROGRESS não existe: usa ADC_RECOVERY_FAILED como WARNING.
        DiagnosticManager::report_fault(DiagnosticCode::ADC_RECOVERY_FAILED, FaultSeverity::WARNING,
                                        static_cast<uint16_t>(ems::hal::adc_get_timeout_count()),
                                        static_cast<uint16_t>(ems::hal::adc_get_recovery_retries()));
    } else {
        DiagnosticManager::clear_fault_if_not_critical(DiagnosticCode::ADC_RECOVERY_FAILED);
    }

    // R1/SEN-5: erros DMA do ADC (canal desabilitado pelo hardware, amostras congeladas
    // parecendo válidas) eram só contados em g_adc_dma_faults, sem DTC. O rearm em
    // adc_idle_poll recupera os canais; aqui torna-se a falha visível no diagnóstico.
    {
        const uint32_t dma_faults = ems::hal::adc_get_dma_fault_count();
        static uint32_t s_last_dma_faults = 0u;
        if (dma_faults != s_last_dma_faults) {
            s_last_dma_faults = dma_faults;
            DiagnosticManager::report_fault(DiagnosticCode::ADC_DMA_FAULT, FaultSeverity::WARNING,
                                            static_cast<uint16_t>(dma_faults), 0u);
        }
    }

    if (adc_failed || adc_recovering) {
        // Sem leitura confiável de MAP/TPS: a ISR já aplicou o fallback. Não avalia faixa nem plausibilidade
        // (os dados de fallback não são medição).
        return;
    }

    const ems::drv::SensorData d = ems::drv::sensors_get();
    const auto map_faulted = (d.fault_bits >> static_cast<uint8_t>(ems::drv::SensorId::MAP)) & 1u;
    const auto tps_faulted = (d.fault_bits >> static_cast<uint8_t>(ems::drv::SensorId::TPS)) & 1u;

    if (map_faulted != 0u) {
        DiagnosticManager::report_fault(DiagnosticCode::MAP_SENSOR_RANGE, FaultSeverity::WARNING,
                                        ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::MAP), 0u);
    } else {
        DiagnosticManager::clear_fault(DiagnosticCode::MAP_SENSOR_RANGE);
    }
    if (tps_faulted != 0u) {
        DiagnosticManager::report_fault(DiagnosticCode::TPS_SENSOR_RANGE, FaultSeverity::WARNING,
                                        ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::TPS), 0u);
    } else {
        DiagnosticManager::clear_fault(DiagnosticCode::TPS_SENSOR_RANGE);
    }

    // SEN-10: CLT/IAT/pressões atuavam via fault_bits (limp/corte) mas não deixavam DTC —
    // falha intermitente invisível para o técnico. Reporta a partir dos fault_bits commitados.
    const auto clt_faulted = (d.fault_bits >> static_cast<uint8_t>(ems::drv::SensorId::CLT)) & 1u;
    if (clt_faulted != 0u) {
        DiagnosticManager::report_fault(DiagnosticCode::CLT_SENSOR_RANGE, FaultSeverity::WARNING,
                                        ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::CLT), 0u);
    } else {
        DiagnosticManager::clear_fault(DiagnosticCode::CLT_SENSOR_RANGE);
    }
    const auto iat_faulted = (d.fault_bits >> static_cast<uint8_t>(ems::drv::SensorId::IAT)) & 1u;
    if (iat_faulted != 0u) {
        DiagnosticManager::report_fault(DiagnosticCode::IAT_SENSOR_RANGE, FaultSeverity::WARNING,
                                        ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::IAT), 0u);
    } else {
        DiagnosticManager::clear_fault(DiagnosticCode::IAT_SENSOR_RANGE);
    }
    // Pressões: raw abaixo da faixa (50) = LOW, acima (4050) = HIGH.
    const auto fuel_faulted = (d.fault_bits >> static_cast<uint8_t>(ems::drv::SensorId::FUEL_PRESS)) & 1u;
    if (fuel_faulted != 0u) {
        const uint16_t raw = ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::FUEL_PRESS);
        DiagnosticManager::report_fault(
            (raw < 50u) ? DiagnosticCode::FUEL_PRESS_LOW : DiagnosticCode::FUEL_PRESS_HIGH,
            FaultSeverity::WARNING, raw, 0u);
    } else {
        DiagnosticManager::clear_fault(DiagnosticCode::FUEL_PRESS_LOW);
        DiagnosticManager::clear_fault(DiagnosticCode::FUEL_PRESS_HIGH);
    }
    const auto oil_faulted = (d.fault_bits >> static_cast<uint8_t>(ems::drv::SensorId::OIL_PRESS)) & 1u;
    if (oil_faulted != 0u) {
        const uint16_t raw = ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::OIL_PRESS);
        DiagnosticManager::report_fault(
            (raw < 50u) ? DiagnosticCode::OIL_PRESS_LOW : DiagnosticCode::OIL_PRESS_HIGH,
            FaultSeverity::WARNING, raw, 0u);
    } else {
        DiagnosticManager::clear_fault(DiagnosticCode::OIL_PRESS_LOW);
        DiagnosticManager::clear_fault(DiagnosticCode::OIL_PRESS_HIGH);
    }

    // Plausibilidade MAP×TPS×RPM sobre o snapshot commitado e o RPM atual do decoder.
    const uint32_t rpm_x10 = ems::drv::ckp_snapshot().rpm_x10;
    if (!DiagnosticManager::check_sensor_plausibility(d.map_bar_x1000, d.tps_pct_x10, rpm_x10)) {
        DiagnosticManager::report_fault(DiagnosticCode::MAP_TPS_CORRELATION, FaultSeverity::WARNING,
                                        d.map_bar_x1000, d.tps_pct_x10);
    } else {
        DiagnosticManager::clear_fault(DiagnosticCode::MAP_TPS_CORRELATION);
    }
}

}  // namespace ems::engine
