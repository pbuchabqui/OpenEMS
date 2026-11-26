#pragma once

#include "drv/ckp.h"
#include <cstdint>

namespace ems::engine {

constexpr uint8_t  kMisfireWindowTeeth    = 10u;   // dentes da janela de potência (~60°)
constexpr uint32_t kMisfireThresholdQ8    = 287u;  // 1.12 em Q8 (256 × 1.12)
constexpr uint8_t  kMisfireDebounceCycles = 3u;    // ciclos consecutivos para confirmar
constexpr uint8_t  kMisfireFaultThreshold = 5u;    // eventos acumulados (contador de diagnostico; o DTC usa o balde)
// Balde com vazamento por cilindro: +Inc por evento confirmado, -1 por janela de potencia.
// DTC com nivel >= Fault: falha persistente (>~3/8 das combustoes) enche, evento esporadico esvazia.
constexpr uint8_t  kMisfireBucketInc      = 8u;
constexpr uint8_t  kMisfireBucketFault    = 40u;

void misfire_init() noexcept;
// Refaz só o mapa dente→cilindro (após mudar trigger_tooth0_engine_deg); preserva contadores.
void misfire_rebuild_map() noexcept;
void misfire_reset() noexcept;

// Inibe toda a detecção (ex.: decel cut, arranque) — sem combustão é esperado.
// Chame com true quando corte intencional estiver ativo; false para retomar.
void misfire_set_all_inhibit(bool inhibit) noexcept;

// Retorna número de eventos de misfire acumulados desde o último clear.
// Seguro para leitura fora do ISR (uint8_t = atômico em ARM).
uint8_t misfire_get_event_count(uint8_t cyl) noexcept;
void    misfire_clear_events(uint8_t cyl) noexcept;
// true enquanto o balde do cilindro esta no nivel de falha (DTC de misfire).
bool    misfire_fault_active(uint8_t cyl) noexcept;

}  // namespace ems::engine

// Hook chamado no ISR do CKP (ems::drv namespace, igual aos outros hooks).
// Implementação forte em misfire_detect.cpp substitui o símbolo fraco de ckp.cpp.
namespace ems::drv {
void misfire_on_tooth(const CkpSnapshot& snap) noexcept;
}  // namespace ems::drv
