#pragma once

#include <cstdint>

#include "drv/ckp.h"

namespace ems::engine {

// ── Amostragem de MAP em janela angular por cilindro + auto-balanceamento ────
// (estilo FOME modules/map_averaging, changelog #610)
//
// A cada dente real do CKP (6° de virabrequim), o valor corrente do MAP é
// acumulado na janela activa. A janela do cilindro c abre no TDC de admissão
// dele (cyl_tdc_deg(c) + 360°, ângulo de motor: ângulo do gatilho +
// trigger_tooth0_engine_deg, o mesmo do escalonador) mais map_window_open_deg
// (deslocamento, 0-179°; default 0) e dura map_window_len_deg (default 180°).
// Slot = cilindro físico (ordem de disparo vem de kFiringOrder). Num 4
// cilindros os eventos de admissão se repetem a cada 180°, então uma janela de
// 180° em qualquer fase cancela a ondulação por evento: não há calibração por
// motor — só o offset do gatilho (trigger_tooth0_engine_deg) tem de estar certo,
// como para a ignição. Janelas < 180° dependem de fase e de forma da ondulação.
// O gap do 60-2 deixa 12° sem amostra em uma janela por volta (cancelamento
// incompleto em cerca de 7 % da amplitude da ondulação).
//
// Ao fechar cada janela guarda-se a média; quando as 4 janelas de um ciclo
// fecham, actualiza-se o desvio EMA de cada slot face à média dos quatro
// (balanceamento — assimetria de colector por cilindro). Requer FULL_SYNC +
// fase de came confirmada (cmp_confirms ≥ 2); sem came a atribuição 720° é
// ambígua.
//
// Contexto: chamado da ISR do CKP (via sensors_on_tooth) — só inteiros; a
// única divisão ocorre no fecho de janela (~4×/ciclo). O combustível, com
// map_window_use_for_fuel=1, usa a última janela fechada
// (map_window_latest_bar_x1000, idade média de 90° a 270°), não a média dos
// 720°. Em transiente a janela atrasa mais que o IIR do driver: por isso
// continua opt-in e desligada por padrão; só vale ligar com ondulação medida
// em motor que justifique (ver docs/fueling_system.md).

// Chamada por dente. map_bar_x1000 = leitura instantânea já convertida.
// Gate interno: map_window_enable == 0 → no-op imediato.
void map_window_on_tooth(const ems::drv::CkpSnapshot& snap,
                         uint16_t map_bar_x1000) noexcept;

// Última média fechada do slot (bar × 1000; 0 = ainda sem janela fechada).
uint16_t map_window_slot_bar_x1000(uint8_t slot) noexcept;

// Desvio EMA (α = 1/8) do slot vs média dos 4 slots (bar × 1000, com sinal).
int16_t map_window_balance_x1000(uint8_t slot) noexcept;

// Nº de ciclos completos (4 janelas fechadas) — diagnóstico e gate de
// validade (map_window_cycles() == 0 → nenhuma média viva, não confiar).
// Perda de FULL_SYNC / came zera este contador (e os slots) para o fuel
// não reutilizar MAP de pré-dropout no re-lock.
uint32_t map_window_cycles() noexcept;

// Média da última janela fechada (qualquer slot), bar × 1000; 0 = nenhuma ainda.
// Mesmos gates de validade de map_window_mean_bar_x1000.
uint16_t map_window_latest_bar_x1000() noexcept;

// Média dos 4 slots do ciclo mais recente (bar × 1000). Não decide
// freshness/validade nem viés de calibração — caller (main_stm32.cpp) deve
// checar map_window_enable, FULL_SYNC+cmp_confirms≥2 NO INSTANTE DO USO
// (não só quando a janela fechou — evita servir média congelada após perda
// de sync) e map_window_cycles() > 0 antes de confiar neste valor. Ver
// AVISO de calibração acima antes de usar para combustível.
uint16_t map_window_mean_bar_x1000() noexcept;

// Reset total (init / host tests / perda de sync prolongada).
void map_window_reset() noexcept;

}  // namespace ems::engine
