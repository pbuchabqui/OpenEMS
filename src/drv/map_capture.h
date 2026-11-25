#pragma once
/**
 * Captura do MAP bruto por dente (diagnóstico de bancada/motor, só leitura).
 *
 * Grava a contagem ADC do canal MAP lida em cada dente real do CKP, ao longo de N ciclos
 * de 720° alinhados ao dente 0 da fase A, para medir a ondulação de admissão, o atraso do
 * sensor e a fase por cilindro com dados reais. Não toca o combustível nem a calibração.
 *
 * Contexto: sensors_on_tooth (ISR do CKP). Custo ocioso: uma leitura de byte; armado: um
 * armazenamento de 3 bytes por dente. Sem alocação: o buffer é estático e é a própria
 * página 0x0E do protocolo (só leitura), lida em pedaços pelo comando 'r'.
 *
 * Layout da página (little-endian):
 *   [0]      versão do layout (1)
 *   [1]      estado (MapCaptureState)
 *   [2..3]   amostras gravadas
 *   [4..5]   amostras pedidas (ciclos × 116)
 *   [6]      ciclos pedidos
 *   [7]      reservado (0)
 *   [8..11]  rpm×10 na primeira amostra
 *   [12..15] rpm×10 na última amostra
 *   [16..17] trigger_tooth0_engine_deg (ângulo de motor do dente 0, para o analisador)
 *   [18..19] amostras por ciclo (116 = 2 voltas × 58 dentes reais)
 *   [20..23] reservado (0)
 *   [24..]   amostras de 3 bytes: [raw & 0xFF] [(raw >> 8) & 0x0F | 0x80 se a amostra é inválida]
 *            [dente 0-57 | 0x40 se fase A]
 * A amostra do dente k é a última conversão do ADC disponível quando o dente k chega: a
 * conversão foi disparada no máximo um dente antes (confirmar o alinhamento na bancada).
 */
#include <cstdint>

#include "drv/ckp.h"

namespace ems::drv {

enum class MapCaptureState : uint8_t {
    IDLE = 0,        ///< nunca armada ou resetada
    ARMED = 1,       ///< espera FULL_SYNC + dente 0 da fase A
    CAPTURING = 2,
    DONE = 3,        ///< todas as amostras pedidas gravadas
    ABORTED = 4,     ///< sync perdido ou dente fora de sequência durante a captura
};

inline constexpr uint8_t  kMapCaptureMaxCycles = 8u;
inline constexpr uint16_t kMapCaptureSamplesPerCycle = 116u;   // 2 voltas × 58 dentes reais
inline constexpr uint16_t kMapCaptureHeaderBytes = 24u;
inline constexpr uint16_t kMapCaptureSampleBytes = 3u;
inline constexpr uint16_t kMapCapturePageBytes = static_cast<uint16_t>(
    kMapCaptureHeaderBytes +
    kMapCaptureMaxCycles * kMapCaptureSamplesPerCycle * kMapCaptureSampleBytes);

/// Arma a captura de `cycles` ciclos (1..kMapCaptureMaxCycles). false se já capturando.
bool map_capture_arm(uint8_t cycles, uint16_t trigger_tooth0_engine_deg) noexcept;

/// ARMED ou CAPTURING (gate barato para a ISR do dente).
bool map_capture_active() noexcept;

/// Uma amostra por dente real. `raw` = contagem ADC do MAP; `adc_ok` = false durante recuperação do ADC.
void map_capture_on_tooth(const CkpSnapshot& snap, uint16_t raw, bool adc_ok) noexcept;

MapCaptureState map_capture_state() noexcept;

/// Página 0x0E (cabeçalho + amostras), viva: ler fora de CAPTURING.
uint8_t* map_capture_page() noexcept;

/// Reset total (init / testes de host).
void map_capture_reset() noexcept;

}  // namespace ems::drv
