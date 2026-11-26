#include "hal/critical_section.h"
#include "drv/sensors.h"

#include <cstddef>
#include <cstdint>
#include <type_traits>

#if __has_include("hal/adc.h")
#include "hal/adc.h"
#elif __has_include("adc.h")
#include "adc.h"
#endif

namespace {

using ems::drv::SensorData;
using ems::drv::SensorId;
using ems::drv::SensorRange;
using ems::drv::kFallbackMapBarX1000;
using ems::drv::kFallbackCltDegcX10;
using ems::drv::kFallbackIatDegcX10;

constexpr uint8_t  kFaultLimit         = 3u;
// APP/ETB: teto 4000 (mesma margem do knock). Comparação é raw > max:
// 4000 não arma, 4095 (curto a VCC num ADC de 12 bits) arma.
constexpr uint16_t kPedalAdcMin        = 50u;
constexpr uint16_t kPedalAdcMax        = 4000u;
// 3 strikes no tick de 100 ms. No tick de 2 ms o tempo tem de continuar ~300 ms.
constexpr uint16_t kPedalFaultMs       = 300u;
// Um laço atrasado não pode cumprir os 300 ms numa amostra só.
constexpr uint32_t kPedalDtCapMs       = 50u;
constexpr uint16_t kRealTeethPerRev    = 58u;
constexpr uint16_t kFastSamplesPerRev  = 12u;

constexpr uint16_t kFallbackTpsPctX10  = 0u;

// TIM5: 250 MHz / prescaler 4 = 62.5 MHz efetivo = 16 ns/tick
// TIM6 trigger: mesmo clock efetivo usado no cálculo
// Razão 1:1 — nenhuma conversão de escala necessária.
// Confirmado por TIM5 input-capture clock
constexpr uint32_t kMafTim5ClockHz = 62500000u;

// 5 % de 4095: abaixo disso a pressão de combustível é tratada como "sem leitura válida" (ver sensors_tick_50ms).
constexpr uint16_t kFuelPressMinValidRaw = 205u;

struct FaultTracker {
    SensorRange range;
    uint8_t     consecutive_bad;
    uint8_t     consecutive_good;   // SEN-2: debounce de cura (N boas consecutivas)
    bool        active;
};

// [FIX-1] ranges canônicos definidos em um único lugar; usados tanto na
//         inicialização estática quanto em reset_state().
//         MAP (0): 50..4095  — full-scale válido para 16-bit e 12-bit
//         MAF (1): 10..4095  — sinal de tensão, 0 absoluto = chicote aberto
//         TPS (2): 50..4095  — igual ao MAP
//         CLT (3): 100..3800 — NTC: fio aberto → 4095, curto → 0
//         IAT (4): 100..3900 — NTC com range ligeiramente maior
//         O2  (5): 10..4095  — sinal banda estreita, 0 = sensor frio
//         FUEL(6): 50..4050  — transdutor pressão com dead-band nas bordas
//         OIL (7): 50..4050  — idem
constexpr FaultTracker kDefaultFault[8] = {
    {{  50u, 4095u}, 0u, 0u, false},  // MAP
    {{  10u, 4095u}, 0u, 0u, false},  // MAF
    {{  50u, 4095u}, 0u, 0u, false},  // TPS
    {{ 100u, 3800u}, 0u, 0u, false},  // CLT
    {{ 100u, 3900u}, 0u, 0u, false},  // IAT
    {{  10u, 4095u}, 0u, 0u, false},  // O2
    {{  50u, 4050u}, 0u, 0u, false},  // FUEL_PRESS
    {{  50u, 4050u}, 0u, 0u, false},  // OIL_PRESS
};

// FIX-6 (BUG-10): Double buffering para SensorData — elimina race condition
// Problema anterior: volatile + CPSID em sensors_get() NÃO garantem snapshot consistente
// porque sensors_on_tooth() pode atualizar campos individuais entre leituras sucessivas.
// Exemplo: map_bar_x1000 do dente atual, mas clt_degc_x10 do dente anterior.
//
// Solução: sensors_on_tooth() escreve em g_data_staging (buffer secundário).
// sensors_get() faz swap atômico dos ponteiros e copia o buffer "congelado".
// Isso garante que TODOS os campos pertencem ao mesmo instante de amostragem.
static volatile SensorData g_data_staging = {};   // Buffer de escrita (ISR TIM5)
static volatile SensorData g_data_committed = {}; // Buffer de leitura (main loop)
static volatile uint8_t g_data_swap_flag = 0u;    // 0 = staging é válido, 1 = committed é válido

// [FIX-1] inicialização estática agora usa kDefaultFault — idêntico ao reset
static FaultTracker g_fault[8] = {
    kDefaultFault[0], kDefaultFault[1], kDefaultFault[2], kDefaultFault[3],
    kDefaultFault[4], kDefaultFault[5], kDefaultFault[6], kDefaultFault[7],
};

// ── TPS gradient limiter (MS42 §2.2.6.2) ─────────────────────────────────
// C_TPS_HYS:     variação mínima para aceitar actualização (supressão de ruído).
// C_TPS_GRD_MAX: variação máxima por janela de amostragem.
//   Excedida na 1ª vez → congela valor anterior (spike de sensor).
//   Excedida na 2ª vez consecutiva → aceita (movimento rápido real confirmado).
constexpr uint16_t kTpsHysX10    =  5u;   // 0.5 % — histerese
constexpr uint16_t kTpsGrdMaxX10 = 150u;  // 15.0 % por janela de amostragem

static uint16_t g_tps_validated_x10    = 0u;   // último valor aceite/validado
static bool     g_tps_gradient_pending = false; // gradiente excedido no ciclo anterior

static uint16_t g_tps_raw_min = 0u;
static uint16_t g_tps_raw_max = 4095u;

static uint16_t g_app1_raw_min = 0u;
static uint16_t g_app1_raw_max = 4095u;
static uint16_t g_app2_raw_min = 0u;
static uint16_t g_app2_raw_max = 4095u;
static uint16_t g_etb_tps1_raw_min = 0u;
static uint16_t g_etb_tps1_raw_max = 4095u;
static uint16_t g_etb_tps2_raw_min = 0u;
static uint16_t g_etb_tps2_raw_max = 4095u;
static uint16_t g_app_max_delta_pct_x10 = 120u;
static uint16_t g_etb_max_delta_pct_x10 = 120u;
static bool g_etb_harness_present = false;

static uint16_t g_app1_filt = 0u;
static uint16_t g_app2_filt = 0u;
static uint16_t g_etb1_filt = 0u;
static uint16_t g_etb2_filt = 0u;
static bool g_app1_filt_seeded = false;
static bool g_app2_filt_seeded = false;
static bool g_etb1_filt_seeded = false;
static bool g_etb2_filt_seeded = false;

static uint16_t g_app1_bad_ms = 0u;
static uint16_t g_app2_bad_ms = 0u;
static uint16_t g_etb1_bad_ms = 0u;
static uint16_t g_etb2_bad_ms = 0u;
static bool g_app1_fault = false;
static bool g_app2_fault = false;
static bool g_etb1_fault = false;
static bool g_etb2_fault = false;
static bool g_app_plaus_fault = false;
static bool g_etb_plaus_fault = false;

static uint16_t g_map_filt  = 0u;
static bool     g_map_filt_seeded = false;
static uint16_t g_app_plaus_bad_ms = 0u;
static uint16_t g_etb_plaus_bad_ms = 0u;
// g_o2_filt removed — O2 is CAN-only; PA5/ADC1_IN6 is now knock sensor input.

static uint16_t g_tps_buf[4]  = {};
static uint8_t  g_tps_pos     = 0u;
static bool     g_tps_seeded  = false;   // P3: semeia o anel na 1ª amostra (não média com zeros)

static uint16_t g_clt_buf[8]  = {};
static uint8_t  g_clt_pos     = 0u;
static uint16_t g_iat_buf[8]  = {};
static uint8_t  g_iat_pos     = 0u;

// Anéis de média ainda sem amostra: a primeira leitura preenche o anel inteiro. Partindo de
// zero, a média subia aos poucos (CLT/IAT levavam 800 ms para chegar ao valor real) e a
// partida logo após o boot calculava prime e enriquecimento com uma temperatura falsa.
static bool g_slow100_seeded = false;
static bool g_slow50_seeded  = false;
static uint16_t g_fuel_buf[4] = {};
static uint8_t  g_fuel_pos    = 0u;
static uint16_t g_oil_buf[4]  = {};
static uint8_t  g_oil_pos     = 0u;

static uint16_t g_maf_period_buf[4] = {};
static uint8_t  g_maf_period_pos    = 0u;

static int16_t g_clt_table[128] = {};
static int16_t g_iat_table[128] = {};

static uint16_t g_fast_sample_accum = 0u;

// Bench-mode: quando ativo, força CLT/IAT (ADC2) a valores fixos e limpa o fault
// desses canais (sensores físicos ausentes na bancada, sem RC). MAP/TPS NÃO são mais
// forçados — agora são ADC real (PA3/PA4). Sem efeito quando false (produção).
static bool     g_bench_clt_iat      = false;
static int16_t  g_bench_clt_x10      = 900;   // 90,0 °C — motor quente (corr CLT ≈ 1.0)
static int16_t  g_bench_iat_x10      = 250;   // 25,0 °C — ar ambiente (corr IAT ≈ 1.0)
static uint16_t g_bench_map_bar_x1000 = 350u; // 35,0 kPa — idle vacuum
static uint16_t g_bench_tps_pct_x10   = 30u;  // 3,0% — idle TPS
static uint16_t g_bench_app_pct_x10   = 50u;  // 5,0% — acima dos limites de DFCO (0,5%) e de ponto de marcha lenta (2,5%)
static uint16_t g_bench_fuel_press_bar_x1000 = 3000u; // 3.0 bar — pressão nominal
static uint16_t g_bench_oil_press_bar_x1000  = 3000u; // 3.0 bar — acima do threshold dinâmico
static bool     g_tps_pct_cache_valid = false;
static uint16_t g_tps_pct_cache_raw = 0u;
static uint16_t g_tps_pct_cache_min = 0u;
static uint16_t g_tps_pct_cache_max = 0u;
static uint16_t g_tps_pct_cache_x10 = 0u;

// -----------------------------------------------------------------------------
// reset_state — estado canônico usando kDefaultFault [FIX-1]
// -----------------------------------------------------------------------------
// Zera um SensorData VOLATILE byte a byte. `const_cast<SensorData&>(obj) = SensorData{}` acessa um objeto
// volatile por um lvalue não-volatile (UB formal). SensorData não tem inicializadores de membro, então
// SensorData{} é todo-zero e zerar os bytes é equivalente.
static_assert(std::is_standard_layout<SensorData>::value && std::is_trivial<SensorData>::value,
              "zero_sensor_data assume SensorData trivial (SensorData{} == bytes zerados)");
inline void zero_sensor_data(volatile SensorData& d) noexcept {
    volatile uint8_t* p = reinterpret_cast<volatile uint8_t*>(&d);
    for (size_t i = 0u; i < sizeof(SensorData); ++i) { p[i] = 0u; }
}

inline void reset_state() noexcept {
    zero_sensor_data(g_data_staging);  // reset antes de ISRs ativas
    zero_sensor_data(g_data_committed);  // Double buffer também zerado
    g_data_swap_flag = 0u;  // staging é o buffer válido inicial

    g_map_filt  = 0u;
    g_map_filt_seeded = false;
    g_tps_seeded = false;   // P3
    g_tps_pos = 0u;
    g_app_plaus_bad_ms = 0u;
    g_etb_plaus_bad_ms = 0u;


    for (uint8_t i = 0u; i < 4u; ++i) {
        g_tps_buf[i]        = 0u;
        g_fuel_buf[i]       = 0u;
        g_oil_buf[i]        = 0u;
        g_maf_period_buf[i] = 0u;
    }
    for (uint8_t i = 0u; i < 8u; ++i) {
        g_clt_buf[i] = 0u;
        g_iat_buf[i] = 0u;
    }

    g_tps_pos        = 0u;
    g_clt_pos        = 0u;
    g_iat_pos        = 0u;
    g_fuel_pos       = 0u;
    g_oil_pos        = 0u;
    g_maf_period_pos = 0u;
    g_fast_sample_accum    = 0u;
    g_slow100_seeded       = false;
    g_slow50_seeded        = false;
    // g_bench_clt_iat NÃO é resetado aqui — é config de bancada, persiste por
    // sensors_set_bench_clt_iat() até ser desligado explicitamente.
    g_tps_pct_cache_valid  = false;
    g_tps_validated_x10    = 0u;
    g_tps_gradient_pending = false;

    g_tps_raw_min = 0u;
    g_tps_raw_max = 4095u;
    g_app1_raw_min = 0u;
    g_app1_raw_max = 4095u;
    g_app2_raw_min = 0u;
    g_app2_raw_max = 4095u;
    g_etb_tps1_raw_min = 0u;
    g_etb_tps1_raw_max = 4095u;
    g_etb_tps2_raw_min = 0u;
    g_etb_tps2_raw_max = 4095u;
    g_app_max_delta_pct_x10 = 120u;
    g_etb_max_delta_pct_x10 = 120u;
    g_etb_harness_present = false;
    g_app1_filt = 0u;
    g_app2_filt = 0u;
    g_etb1_filt = 0u;
    g_etb2_filt = 0u;
    g_app1_filt_seeded = false;
    g_app2_filt_seeded = false;
    g_etb1_filt_seeded = false;
    g_etb2_filt_seeded = false;
    g_app1_bad_ms = 0u;
    g_app2_bad_ms = 0u;
    g_etb1_bad_ms = 0u;
    g_etb2_bad_ms = 0u;
    g_app1_fault = false;
    g_app2_fault = false;
    g_etb1_fault = false;
    g_etb2_fault = false;
    g_app_plaus_fault = false;
    g_etb_plaus_fault = false;

    // [FIX-1] único ponto de verdade para os ranges padrão
    for (uint8_t i = 0u; i < 8u; ++i) {
        g_fault[i] = kDefaultFault[i];
    }
}

// -----------------------------------------------------------------------------
// Filtro IIR inteiro genérico — α = num/den (ex: 3/10 = 0.3, 1/10 = 0.1)
// Usa int32_t para evitar overflow em operandos uint16_t.
// Nudge ±1 garante convergência monotônica mesmo quando |delta| < den/num.
// -----------------------------------------------------------------------------
inline uint16_t iir(uint16_t y, uint16_t x, int32_t num, int32_t den) noexcept {
    const int32_t delta = static_cast<int32_t>(x) - static_cast<int32_t>(y);
    int32_t step = (delta * num) / den;
    if (step == 0 && delta != 0) {
        step = (delta > 0) ? 1 : -1;
    }
    const int32_t out = static_cast<int32_t>(y) + step;
    if (out <= 0)    { return 0u; }
    if (out >= 4095) { return 4095u; }
    return static_cast<uint16_t>(out);
}

// Igual ao MAP: a primeira amostra semeia. α = 3/10 nas seguintes.
inline uint16_t pedal_iir(uint16_t& y, bool& seeded, uint16_t x) noexcept {
    if (!seeded) {
        y = (x > 4095u) ? 4095u : x;
        seeded = true;
        return y;
    }
    y = iir(y, x, 3, 10);
    return y;
}

// Uma amostra boa zera o acumulador e a falha, como update_strike_fault fazia.
inline void update_time_fault(bool bad, uint32_t dt_ms,
                              uint16_t& bad_ms, bool& active) noexcept {
    if (!bad) {
        bad_ms = 0u;
        active = false;
        return;
    }
    const uint32_t sum = static_cast<uint32_t>(bad_ms) + dt_ms;
    bad_ms = static_cast<uint16_t>(sum > 60000u ? 60000u : sum);
    if (bad_ms >= kPedalFaultMs) { active = true; }
}

inline uint8_t sensor_bit(SensorId id) noexcept {
    return static_cast<uint8_t>(id);
}

// Média de N amostras (N = potência de 2, entre 2 e 8)
inline uint16_t avg_n(const uint16_t* v, uint8_t n) noexcept {
    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < n; ++i) { sum += v[i]; }
    return static_cast<uint16_t>(sum / n);
}

// -----------------------------------------------------------------------------
// Detecção de falha — 3 amostras consecutivas fora do range → fault ativo
// -----------------------------------------------------------------------------
inline void apply_fault(SensorId id, uint16_t raw) noexcept {
    const uint8_t idx = static_cast<uint8_t>(id);
    if (idx >= 8u) { return; }
    FaultTracker& f = g_fault[idx];
    const bool bad = (raw < f.range.min_raw) || (raw > f.range.max_raw);

    if (bad) {
        f.consecutive_good = 0u;
        if (f.consecutive_bad < 255u) { ++f.consecutive_bad; }
        if (f.consecutive_bad >= kFaultLimit) { f.active = true; }
    } else {
        f.consecutive_bad = 0u;
        if (f.consecutive_good < 255u) { ++f.consecutive_good; }
        // SEN-2: cura com debounce — N amostras boas consecutivas, não uma só.
        // Antes, 1 amostra boa curava → conector intermitente oscilava corte/retoma
        // a ~5 Hz com o motor em andamento. Simétrico à confirmação de 3 más.
        if (f.consecutive_good >= kFaultLimit) { f.active = false; }
    }

    const uint8_t bit = sensor_bit(id);
    if (bit >= 8u) { return; }
    // FIX-6 (BUG-10): fault_bits atualizado no staging buffer (escrito pela ISR).
    // SEN-7: RMW sob secção crítica curta — apply_fault corre na ISR (MAP/TPS) e no
    // main (CLT/IAT/FUEL/OIL); sem proteção, uma ISR entre o read e o write do main
    // perdia o bit (commit da ISR publicava CLT=90 °C sem o bit de falha).
    {
        ems::hal::CriticalSectionGuard guard;
        if (f.active) {
            g_data_staging.fault_bits = static_cast<uint8_t>(g_data_staging.fault_bits |  (1u << bit));
        } else {
            g_data_staging.fault_bits = static_cast<uint8_t>(g_data_staging.fault_bits & ~(1u << bit));
        }
    }
}

// Curva carregada pelo usuário/NVM: o init_tables() do sensors_init (que roda DEPOIS do load do
// NVM no boot) não pode sobrescrevê-la com a reta.
static bool g_ntc_curves_loaded = false;

// LUT 128 entradas; raw [0..4095] → índice [0..127] via shift de 5 bits.
// Com curva carregada (NTC real) interpola linearmente entre baldes nos 5 bits baixos: o degrau
// de 32 contagens dava ±3 °C perto de 115 °C. A reta padrão segue em degraus (comportamento
// e hashes de regressão inalterados). As amostras da curva são as do raw = idx*32 (borda esquerda).
inline int16_t lut128(const int16_t* table, uint16_t raw) noexcept {
    const uint8_t idx = static_cast<uint8_t>(raw >> 5u);
    if (!g_ntc_curves_loaded || idx >= 127u) { return table[idx]; }
    const int32_t a = table[idx];
    const int32_t b = table[idx + 1u];
    return static_cast<int16_t>(a + ((b - a) * static_cast<int32_t>(raw & 31u)) / 32);
}

// Tabela padrão linear: -40.0°C a +150.0°C (×10), 128 pontos
inline void init_tables() noexcept {
    if (g_ntc_curves_loaded) { return; }
    for (uint16_t i = 0u; i < 128u; ++i) {
        const int32_t t = -400 + static_cast<int32_t>((1900u * i) / 127u);
        g_clt_table[i] = static_cast<int16_t>(t);
        g_iat_table[i] = static_cast<int16_t>(t);
    }
}

// Escala de pressão (reta por dois pontos); default = 0..2,5 bar em 0..4095 (o antigo raw*2500/4095).
static ems::drv::PressureCal g_fuel_cal = {0u, 0u, 4095u, 2500u};
static ems::drv::PressureCal g_oil_cal  = {0u, 0u, 4095u, 2500u};

inline uint16_t pressure_raw_to_bar_x1000(uint16_t raw, const ems::drv::PressureCal& c) noexcept {
    // SEN-8: satura o raw à faixa calibrada e o resultado a um teto são. Antes
    // extrapolava sem clamp e o cast uint16 dava a volta com cal estreita (raw_b
    // pequeno) → pressão arbitrária na compensação ΔP e na proteção de óleo.
    int32_t r = static_cast<int32_t>(raw);
    if (r < static_cast<int32_t>(c.raw_a)) { r = static_cast<int32_t>(c.raw_a); }
    if (r > static_cast<int32_t>(c.raw_b)) { r = static_cast<int32_t>(c.raw_b); }
    const int32_t span_raw = static_cast<int32_t>(c.raw_b) - static_cast<int32_t>(c.raw_a);
    if (span_raw <= 0) { return c.bar_a_x1000; }
    const int32_t num = (r - static_cast<int32_t>(c.raw_a)) *
                        (static_cast<int32_t>(c.bar_b_x1000) - static_cast<int32_t>(c.bar_a_x1000));
    int32_t bar = static_cast<int32_t>(c.bar_a_x1000) + num / span_raw;
    if (bar < 0)     { bar = 0; }
    if (bar > 20000) { bar = 20000; }   // teto são: 20 bar
    return static_cast<uint16_t>(bar);
}

// MAP: ADC 12-bit 0–3.3 V (raw 4095) → 0..3.00 bar (×1000).
inline uint16_t map_raw_to_bar_x1000(uint16_t raw) noexcept {
    return static_cast<uint16_t>((static_cast<uint32_t>(raw) * 3000u) / 4095u);
}

// VBATT via AN4: divisor externo dimensionado para 0..18V em 0..3.3V ADC.
inline uint16_t vbatt_raw_to_mv(uint16_t raw) noexcept {
    return static_cast<uint16_t>((static_cast<uint32_t>(raw) * 18000u) / 4095u);
}

// TPS: calibração dinâmica min/max → 0..100.0% (×10)
inline uint16_t tps_raw_to_pct_x10(uint16_t raw) noexcept {
    if (g_tps_raw_max <= g_tps_raw_min) { return 0u; }
    if (raw <= g_tps_raw_min)           { return 0u; }
    if (raw >= g_tps_raw_max)           { return 1000u; }
    const uint32_t num = static_cast<uint32_t>(raw - g_tps_raw_min) * 1000u;
    const uint32_t den = static_cast<uint32_t>(g_tps_raw_max - g_tps_raw_min);
    return static_cast<uint16_t>(num / den);
}

inline uint16_t tps_raw_to_pct_x10_cached(uint16_t raw) noexcept {
    if (!g_tps_pct_cache_valid ||
        g_tps_pct_cache_raw != raw ||
        g_tps_pct_cache_min != g_tps_raw_min ||
        g_tps_pct_cache_max != g_tps_raw_max) {
        g_tps_pct_cache_valid = true;
        g_tps_pct_cache_raw = raw;
        g_tps_pct_cache_min = g_tps_raw_min;
        g_tps_pct_cache_max = g_tps_raw_max;
        g_tps_pct_cache_x10 = tps_raw_to_pct_x10(raw);
    }
    return g_tps_pct_cache_x10;
}

inline uint16_t pct_from_cal(uint16_t raw, uint16_t raw_min, uint16_t raw_max) noexcept {
    if (raw_max <= raw_min) { return 0u; }
    if (raw <= raw_min) { return 0u; }
    if (raw >= raw_max) { return 1000u; }
    const uint32_t num = static_cast<uint32_t>(raw - raw_min) * 1000u;
    const uint32_t den = static_cast<uint32_t>(raw_max - raw_min);
    return static_cast<uint16_t>(num / den);
}

inline void refresh_throttle_fault_bits() noexcept {
    uint8_t bits = 0u;
    if (g_app1_fault) { bits |= ems::drv::THROTTLE_FAULT_APP1; }
    if (g_app2_fault) { bits |= ems::drv::THROTTLE_FAULT_APP2; }
    if (g_app_plaus_fault) { bits |= ems::drv::THROTTLE_FAULT_APP_PLAUS; }
    if (g_etb1_fault) { bits |= ems::drv::THROTTLE_FAULT_ETB_TPS1; }
    if (g_etb2_fault) { bits |= ems::drv::THROTTLE_FAULT_ETB_TPS2; }
    if (g_etb_plaus_fault) { bits |= ems::drv::THROTTLE_FAULT_ETB_PLAUS; }
    g_data_staging.throttle_fault_bits = bits;
}

inline uint16_t maf_period_avg4() noexcept {
    return avg_n(g_maf_period_buf, 4);
}

// -----------------------------------------------------------------------------
// Canais rápidos — chamado ~12× por revolução via sensors_on_tooth()
// MAP, MAF-V, TPS, O2 — todos sincronizados ao mesmo ângulo de virabrequim
// -----------------------------------------------------------------------------
void commit_sensor_snapshot() noexcept;

inline void sample_fast_channels() noexcept {
    // NOTA: MAP (PA3/INP15) e TPS (PA4/INP18) agora são ADC real — o bench-mode NÃO
    // os força mais (só CLT/IAT em sensors_tick_100ms). Ligar o DAC do estimulador.

    // P0 #3: Verifica status do ADC antes de ler sensores críticos
    // Se ADC está em recovery ou falhou, usa valores safe defaults (limp-home)
    const bool adc_unavailable = ems::hal::adc_is_recovering() ||
                                  ems::hal::adc_recovery_failed();
    
    if (adc_unavailable) {
        // ADC not available — use safe fallback values and mark MAP fault so that
        // the main loop's limp-mode logic (fault_bits & kFaultBitMap) fires.
        // Without setting the fault bit the engine runs on stale/fake sensor data
        // with no protection (limp mode never activates).
        g_data_staging.map_bar_x1000 = kFallbackMapBarX1000;
        g_data_staging.tps_pct_x10   = kFallbackTpsPctX10;
        g_data_staging.maf_gps_x100  = 0u;
        // FIX C5: mark ALL ADC-sourced channels as faulted, not just MAP.
        // With only MAP faulted, the torque manager sees MAP=fallback but
        // TPS=stale (last good value), creating an inconsistent sensor suite
        // and preventing TPS-based limp-mode paths from activating.
        g_data_staging.fault_bits = static_cast<uint8_t>(
            g_data_staging.fault_bits |
            (1u << static_cast<uint8_t>(SensorId::MAP)) |
            (1u << static_cast<uint8_t>(SensorId::MAF)) |
            (1u << static_cast<uint8_t>(SensorId::TPS)) |
            (1u << static_cast<uint8_t>(SensorId::O2)));
        
        // DTC de ADC em recuperação/falha: reportado fora da ISR (engine/sensors_diag.cpp).

        // Publica o fallback e as falhas já: sem commit o consumidor só os via no próximo
        // produtor (até 50 ms depois) e seguia com o snapshot velho/válido.
        commit_sensor_snapshot();
        return;  // Sai sem atualizar outros sensores
    }
    
    const uint16_t map_raw   = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::MAP);
    const uint16_t mafv_raw  = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::MAF_V);
    const uint16_t tps_raw   = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::TPS);
    // ADC1_IN6 (PA5) formerly O2 — O2 is now CAN-only (wideband via FDCAN1).
    // This channel is repurposed for the knock sensor (piezo + external BP filter).
    const uint16_t knock_raw = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::KNOCK);

    // 1ª amostra semeia o filtro com a leitura real: partindo de 0 o MAP lia baixo (clampado a
    // 0,10 bar) durante a primeira volta após o reset, mesmo com o motor parado em 1 bar.
    if (!g_map_filt_seeded) {
        g_map_filt = map_raw;
        g_map_filt_seeded = true;
    } else {
        g_map_filt = iir(g_map_filt, map_raw, 3, 10);
    }

    // P3: semeia o anel do TPS na 1ª amostra — antes as primeiras 3 amostras rápidas
    // faziam média com zeros e o TPS lia baixo ~¼ de volta após o boot (o MAP já semeia).
    if (!g_tps_seeded) {
        for (uint8_t i = 0u; i < 4u; ++i) { g_tps_buf[i] = tps_raw; }
        g_tps_seeded = true;
    } else {
        g_tps_buf[g_tps_pos] = tps_raw;
    }
    g_tps_pos = static_cast<uint8_t>((g_tps_pos + 1u) & 0x3u);

    apply_fault(SensorId::MAP, map_raw);
    apply_fault(SensorId::TPS, tps_raw);
    // MAF_V é canal reservado: na sequência do ADC1 o slot dele converte o INP19 (pino do
    // knock). Checar faixa ali acusava "MAF fora de faixa" sempre que o knock lia < 10 counts.
    // Sem sensor de MAF não há falha de MAF: o bit fica limpo.
    static_cast<void>(mafv_raw);
    g_data_staging.fault_bits = static_cast<uint8_t>(
        g_data_staging.fault_bits & ~(1u << static_cast<uint8_t>(SensorId::MAF)));
    // O2 fault no longer sourced from ADC — lambda comes via CAN.
    // Clear any stale O2 fault bit so it does not trigger limp mode.
    g_data_staging.fault_bits = static_cast<uint8_t>(
        g_data_staging.fault_bits & ~(1u << static_cast<uint8_t>(SensorId::O2)));

    // Feed knock ADC sample — knock_adc_update() counts samples above threshold
    // only while a window is active (no-op otherwise).
    ems::drv::sensors_hook_knock_sample(knock_raw);

    g_data_staging.map_bar_x1000 = g_fault[static_cast<uint8_t>(SensorId::MAP)].active
                         ? kFallbackMapBarX1000
                         : map_raw_to_bar_x1000(g_map_filt);

    // TPS gradient limiter (MS42 §2.2.6.2: histerese + C_TPS_GRD_MAX + confirm no 2º ciclo)
    {
        const bool tps_fault = g_fault[static_cast<uint8_t>(SensorId::TPS)].active;
        if (tps_fault) {
            g_data_staging.tps_pct_x10 = kFallbackTpsPctX10;
            g_tps_validated_x10        = kFallbackTpsPctX10;
            g_tps_gradient_pending     = false;
        } else {
            const uint16_t tps_new = tps_raw_to_pct_x10_cached(avg_n(g_tps_buf, 4));
            const uint16_t prev    = g_tps_validated_x10;
            const uint16_t delta   = (tps_new >= prev)
                                     ? static_cast<uint16_t>(tps_new - prev)
                                     : static_cast<uint16_t>(prev - tps_new);

            if (delta <= kTpsHysX10) {
                // Abaixo da histerese — suprime ruído, congela valor validado
                g_data_staging.tps_pct_x10 = prev;
                g_tps_gradient_pending      = false;
            } else if (delta < kTpsGrdMaxX10 || g_tps_gradient_pending) {
                // Dentro do gradiente OU confirmação de segundo ciclo consecutivo
                g_data_staging.tps_pct_x10 = tps_new;
                g_tps_validated_x10         = tps_new;
                g_tps_gradient_pending      = false;
            } else {
                // Gradiente excedido pela primeira vez — congela, regista pendente
                g_data_staging.tps_pct_x10 = prev;
                g_tps_gradient_pending      = true;
            }
        }
    }

    // MAF: estimativa por frequência via TIM5 CH1 (250 MHz / prescaler 4 = 62.5 MHz)
    const uint16_t maf_avg_period = maf_period_avg4();
    g_data_staging.maf_gps_x100 = (maf_avg_period > 0u)
                         ? kMafTim5ClockHz / static_cast<uint32_t>(maf_avg_period)
                         : 0u;
    
    // DTCs de faixa (MAP/TPS) e de plausibilidade MAP×TPS NÃO são reportados aqui: varrer a tabela de
    // eventos sob CPSID dentro da ISR do dente atrasa o agendamento de INJ/IGN. engine/sensors_diag.cpp
    // faz isso no laço principal, a partir do snapshot commitado (os fault_bits abaixo seguem imediatos).

    // Bench mode força SÓ CLT/IAT (sensors_tick_100ms): MAP/TPS são ADC real
    // (PA3/PA4 vêm dos DACs do estimulador) — o override que vivia aqui
    // congelava MAP=35kPa/TPS=3% e invalidava sweeps com o 'B' ligado
    // (TPS 3% fixo ainda disparava o decel fuel cut em alta rotação).

    // Publish immediately so the 2 ms fuel loop sees live MAP/TPS/faults.
    // (Previously only sensors_tick_100ms committed → up to ~100 ms of stale load.)
    commit_sensor_snapshot();
}

// Double buffering: staging → committed under short critical section.
// Called after every producer that mutates staging (fast, 50 ms, 100 ms).
void commit_sensor_snapshot() noexcept {
    ems::hal::critical_enter();
    g_data_committed.map_bar_x1000          = g_data_staging.map_bar_x1000;
    g_data_committed.maf_gps_x100           = g_data_staging.maf_gps_x100;
    g_data_committed.tps_pct_x10            = g_data_staging.tps_pct_x10;
    g_data_committed.clt_degc_x10           = g_data_staging.clt_degc_x10;
    g_data_committed.iat_degc_x10           = g_data_staging.iat_degc_x10;
    g_data_committed.fuel_press_bar_x1000   = g_data_staging.fuel_press_bar_x1000;
    g_data_committed.oil_press_bar_x1000    = g_data_staging.oil_press_bar_x1000;
    g_data_committed.vbatt_mv               = g_data_staging.vbatt_mv;
    g_data_committed.vbatt_fault            = g_data_staging.vbatt_fault;
    g_data_committed.fault_bits             = g_data_staging.fault_bits;
    g_data_committed.app1_pct_x10           = g_data_staging.app1_pct_x10;
    g_data_committed.app2_pct_x10           = g_data_staging.app2_pct_x10;
    g_data_committed.app_pct_x10            = g_data_staging.app_pct_x10;
    g_data_committed.etb_tps1_pct_x10       = g_data_staging.etb_tps1_pct_x10;
    g_data_committed.etb_tps2_pct_x10       = g_data_staging.etb_tps2_pct_x10;
    g_data_committed.etb_tps_pct_x10        = g_data_staging.etb_tps_pct_x10;
    g_data_committed.throttle_fault_bits    = g_data_staging.throttle_fault_bits;
    g_data_committed.an1_raw                = g_data_staging.an1_raw;
    g_data_committed.an2_raw                = g_data_staging.an2_raw;
    g_data_committed.an3_raw                = g_data_staging.an3_raw;
    g_data_committed.an4_raw                = g_data_staging.an4_raw;
    ems::hal::critical_exit();
}

}  // namespace

// =============================================================================
// API pública
// =============================================================================
namespace ems::drv {

// Definições fracas dos ganchos do ENGINE (ver sensors.h). Sem ENGINE linkado: knock e janela de MAP inertes.
__attribute__((weak)) void sensors_hook_knock_sample(uint16_t raw) noexcept { static_cast<void>(raw); }
__attribute__((weak)) bool sensors_hook_map_window_enabled() noexcept { return false; }
__attribute__((weak)) void sensors_hook_map_window_sample(const CkpSnapshot& snap, uint16_t map_bar_x1000) noexcept {
    static_cast<void>(snap); static_cast<void>(map_bar_x1000);
}

bool validate_sensor_range(SensorId id, uint16_t raw_value) noexcept {
    const FaultTracker& f = g_fault[static_cast<uint8_t>(id)];
    return (raw_value >= f.range.min_raw) && (raw_value <= f.range.max_raw);
}

bool validate_sensor_values(const SensorData& data) noexcept {
    // Validate MAP: 0.10 bar to 3.00 bar (×10)
    if ((data.map_bar_x1000 < 100u) || (data.map_bar_x1000 > 3000u)) {
        return false;
    }
    
    // Validate CLT: -40°C to +150°C (×10)
    if ((data.clt_degc_x10 < -400) || (data.clt_degc_x10 > 1500)) {
        return false;
    }
    
    // Validate IAT: -40°C to +150°C (×10)
    if ((data.iat_degc_x10 < -400) || (data.iat_degc_x10 > 1500)) {
        return false;
    }
    
    // Validate TPS: 0% to 100% (×10)
    if (data.tps_pct_x10 > 1000u) {
        return false;
    }
    
    // Validate battery voltage: 6V to 18V
    if ((data.vbatt_mv < 6000u) || (data.vbatt_mv > 18000u)) {
        return false;
    }
    
    // Validate fuel pressure: 0 bar to 5.00 bar (×10)
    if (data.fuel_press_bar_x1000 > 5000u) {
        return false;
    }
    
    // Validate oil pressure: 0 bar to 10.00 bar (×10)
    if (data.oil_press_bar_x1000 > 10000u) {
        return false;
    }
    
    return true;
}

uint8_t get_sensor_health_status() noexcept {
    uint8_t status = 0u;
    
    // Check critical sensors for limp mode
    if (g_fault[static_cast<uint8_t>(SensorId::MAP)].active) {
        status |= (1u << 0u);
    }
    if (g_fault[static_cast<uint8_t>(SensorId::CLT)].active) {
        status |= (1u << 1u);
    }
    if (g_fault[static_cast<uint8_t>(SensorId::TPS)].active) {
        status |= (1u << 2u);
    }
    
    return status;
}

void sensors_init() noexcept {
    ems::hal::adc_init();
    init_tables();
    reset_state();
}

// FIX-2 (revisado): CkpSnapshot não expõe tooth_period_tim5_ticks.
// Converte tooth_period_ns → ticks usando o clock efetivo do TIM5.
// TIM5: 250 MHz / prescaler 4 = 62.5 MHz -> 1 tick = 16 ns
//   ticks = ns / 16
// TIM6 trigger opera no mesmo clock efetivo → razão 1:1,
// adc_trigger_on_tooth usa o valor diretamente sem nova conversão.
void sensors_on_tooth(const CkpSnapshot& snap) noexcept {
    const uint32_t ticks = snap.tooth_period_ns >> 4u;
    ems::hal::adc_trigger_on_tooth(ticks);

    // MAP em janela angular por cilindro (engine/map_window, via gancho) — gate barato
    // pelo enable antes de tocar no ADC; mesmo critério de recovery dos
    // canais rápidos (amostra de ADC em recuperação não entra na média).
    if (ems::drv::sensors_hook_map_window_enabled() &&
        !ems::hal::adc_is_recovering() && !ems::hal::adc_recovery_failed()) {
        const uint16_t raw =
            ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::MAP);
        ems::drv::sensors_hook_map_window_sample(snap, map_raw_to_bar_x1000(raw));
    }

    g_fast_sample_accum = static_cast<uint16_t>(
        g_fast_sample_accum + kFastSamplesPerRev);
    if (g_fast_sample_accum >= kRealTeethPerRev) {
        g_fast_sample_accum = static_cast<uint16_t>(
            g_fast_sample_accum - kRealTeethPerRev);
        sample_fast_channels();
    }
}

void sensors_tick_50ms() noexcept {
    if (g_bench_clt_iat) {
        // Bench HIL: sem sensores de pressão físicos — força valores nominais
        // e limpa faults para não acionarem proteção de corte.
        g_fault[static_cast<uint8_t>(SensorId::FUEL_PRESS)].active = false;
        g_fault[static_cast<uint8_t>(SensorId::FUEL_PRESS)].consecutive_bad = 0u;
        g_fault[static_cast<uint8_t>(SensorId::FUEL_PRESS)].consecutive_good = 0u;
        g_fault[static_cast<uint8_t>(SensorId::OIL_PRESS)].active = false;
        g_fault[static_cast<uint8_t>(SensorId::OIL_PRESS)].consecutive_bad = 0u;
        g_fault[static_cast<uint8_t>(SensorId::OIL_PRESS)].consecutive_good = 0u;
        g_data_staging.fuel_press_bar_x1000 = g_bench_fuel_press_bar_x1000;
        g_data_staging.oil_press_bar_x1000  = g_bench_oil_press_bar_x1000;
        return;
    }

    const uint16_t fuel_raw = ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::FUEL_PRESS);
    const uint16_t oil_raw  = ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::OIL_PRESS);

    if (!g_slow50_seeded) {
        g_slow50_seeded = true;
        for (uint8_t i = 0u; i < 4u; ++i) { g_fuel_buf[i] = fuel_raw; g_oil_buf[i] = oil_raw; }
    }
    g_fuel_buf[g_fuel_pos] = fuel_raw;
    g_fuel_pos = static_cast<uint8_t>((g_fuel_pos + 1u) & 0x3u);

    g_oil_buf[g_oil_pos] = oil_raw;
    g_oil_pos = static_cast<uint8_t>((g_oil_pos + 1u) & 0x3u);

    apply_fault(SensorId::FUEL_PRESS, fuel_raw);
    apply_fault(SensorId::OIL_PRESS,  oil_raw);

    // Sem sensor (pino flutuando ou puxado a ~0 V) a leitura vem baixa e variável; tratada como pressão
    // real, a compensação de ΔP enriquecia até 2,45× e fazia o PW oscilar. Abaixo de 5 % do fundo de
    // escala (0,25 V de um transdutor 0,5-4,5 V) vira "sem leitura válida": pressão 0 → o ΔP não corrige
    // (fator 1,0). NÃO é falha de sensor: a falha (janela 50..4050) corta combustível acima de 500 RPM.
    const uint16_t fuel_avg_raw = avg_n(g_fuel_buf, 4);
    g_data_staging.fuel_press_bar_x1000 = (fuel_avg_raw < kFuelPressMinValidRaw)
        ? 0u
        : pressure_raw_to_bar_x1000(fuel_avg_raw, g_fuel_cal);
    g_data_staging.oil_press_bar_x1000 = pressure_raw_to_bar_x1000(avg_n(g_oil_buf, 4), g_oil_cal);
    commit_sensor_snapshot();
}

// APP1/2 e TPS da borboleta. O laço de 2 ms chama isto antes de sensors_get().
// dt_ms é o tempo desde a chamada anterior; o cap fica aqui para o teste
// alcançar a política sem o laço do firmware.
void sensors_tick_pedal(uint32_t dt_ms) noexcept {
    if (dt_ms > kPedalDtCapMs) { dt_ms = kPedalDtCapMs; }

    const uint16_t app1_raw = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::APP1);
    const uint16_t app2_raw = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::APP2);
    const uint16_t etb1_raw = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::ETB_TPS1);
    const uint16_t etb2_raw = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::ETB_TPS2);

    g_data_staging.an1_raw = app1_raw;
    g_data_staging.an2_raw = app2_raw;
    g_data_staging.an3_raw = etb1_raw;
    g_data_staging.an4_raw = etb2_raw;

    const uint16_t app1 = pedal_iir(g_app1_filt, g_app1_filt_seeded, app1_raw);
    const uint16_t app2 = pedal_iir(g_app2_filt, g_app2_filt_seeded, app2_raw);
    const uint16_t etb1 = pedal_iir(g_etb1_filt, g_etb1_filt_seeded, etb1_raw);
    const uint16_t etb2 = pedal_iir(g_etb2_filt, g_etb2_filt_seeded, etb2_raw);

    update_time_fault(app1_raw < kPedalAdcMin || app1_raw > kPedalAdcMax,
                      dt_ms, g_app1_bad_ms, g_app1_fault);
    update_time_fault(app2_raw < kPedalAdcMin || app2_raw > kPedalAdcMax,
                      dt_ms, g_app2_bad_ms, g_app2_fault);
    update_time_fault(etb1_raw < kPedalAdcMin || etb1_raw > kPedalAdcMax,
                      dt_ms, g_etb1_bad_ms, g_etb1_fault);
    update_time_fault(etb2_raw < kPedalAdcMin || etb2_raw > kPedalAdcMax,
                      dt_ms, g_etb2_bad_ms, g_etb2_fault);

    g_data_staging.app1_pct_x10 = g_app1_fault ? 0u :
        pct_from_cal(app1, g_app1_raw_min, g_app1_raw_max);
    g_data_staging.app2_pct_x10 = g_app2_fault ? 0u :
        pct_from_cal(app2, g_app2_raw_min, g_app2_raw_max);
    g_data_staging.etb_tps1_pct_x10 = g_etb1_fault ? 0u :
        pct_from_cal(etb1, g_etb_tps1_raw_min, g_etb_tps1_raw_max);
    g_data_staging.etb_tps2_pct_x10 = g_etb2_fault ? 0u :
        pct_from_cal(etb2, g_etb_tps2_raw_min, g_etb_tps2_raw_max);

    bool app_plaus_now = false;
    bool etb_plaus_now = false;
    if (!g_app1_fault && !g_app2_fault) {
        const uint16_t a1 = g_data_staging.app1_pct_x10;
        const uint16_t a2 = g_data_staging.app2_pct_x10;
        const uint16_t delta = (a1 > a2) ? static_cast<uint16_t>(a1 - a2)
                                         : static_cast<uint16_t>(a2 - a1);
        if (delta > g_app_max_delta_pct_x10) {
            app_plaus_now = true;
        }
    }
    if (!g_etb1_fault && !g_etb2_fault) {
        const uint16_t t1 = g_data_staging.etb_tps1_pct_x10;
        const uint16_t t2 = g_data_staging.etb_tps2_pct_x10;
        const uint16_t delta = (t1 > t2) ? static_cast<uint16_t>(t1 - t2)
                                         : static_cast<uint16_t>(t2 - t1);
        if (delta > g_etb_max_delta_pct_x10) {
            etb_plaus_now = true;
        }
    }
    update_time_fault(app_plaus_now, dt_ms, g_app_plaus_bad_ms, g_app_plaus_fault);
    update_time_fault(etb_plaus_now, dt_ms, g_etb_plaus_bad_ms, g_etb_plaus_fault);

    if (g_bench_clt_iat) {
        // Banco HIL: pedal ausente — o PC0/PC2 flutuam e o ruído liga/desliga a correção
        // de ponto de marcha lenta. Força pedal fixo (sem DFCO nem correção de marcha lenta)
        // e limpa os faults de APP.
        g_app1_fault = false;
        g_app2_fault = false;
        g_app_plaus_fault = false;
        g_data_staging.app1_pct_x10 = g_bench_app_pct_x10;
        g_data_staging.app2_pct_x10 = g_bench_app_pct_x10;
        g_data_staging.app_pct_x10  = g_bench_app_pct_x10;
    } else if (g_app1_fault || g_app2_fault || g_app_plaus_fault) {
        g_data_staging.app_pct_x10 = 0u;
    } else {
        g_data_staging.app_pct_x10 = (g_data_staging.app1_pct_x10 < g_data_staging.app2_pct_x10)
            ? g_data_staging.app1_pct_x10 : g_data_staging.app2_pct_x10;
    }

    if (g_etb1_fault || g_etb2_fault || g_etb_plaus_fault) {
        g_data_staging.etb_tps_pct_x10 = 0u;
    } else {
        g_data_staging.etb_tps_pct_x10 = static_cast<uint16_t>(
            (static_cast<uint32_t>(g_data_staging.etb_tps1_pct_x10) +
             static_cast<uint32_t>(g_data_staging.etb_tps2_pct_x10)) / 2u);
    }

    refresh_throttle_fault_bits();
    commit_sensor_snapshot();
}

bool sensors_map_baro_bar_x100(uint16_t* out) noexcept {
    if (out == nullptr) { return false; }
    if (ems::hal::adc_is_recovering() || ems::hal::adc_recovery_failed()) {
        return false;
    }
    const uint16_t raw = ems::hal::adc_primary_read(ems::hal::AdcPrimaryChannel::MAP);
    const FaultTracker& map = g_fault[static_cast<uint8_t>(SensorId::MAP)];
    // O bit de falha só anda no dente. Parado, o raw desta leitura é a faixa.
    if (raw < map.range.min_raw || raw > map.range.max_raw) { return false; }
    const uint16_t bar_x100 = static_cast<uint16_t>(map_raw_to_bar_x1000(raw) / 10u);
    if (bar_x100 < 70u || bar_x100 > 110u) { return false; }
    *out = bar_x100;
    return true;
}

// CLT/IAT e VBATT. APP/ETB saíram daqui: sensors_tick_pedal().
void sensors_tick_100ms() noexcept {
    const uint16_t clt_raw = ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::CLT);
    const uint16_t iat_raw = ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::IAT);

    if (!g_slow100_seeded) {
        g_slow100_seeded = true;
        for (uint8_t i = 0u; i < 8u; ++i) { g_clt_buf[i] = clt_raw; g_iat_buf[i] = iat_raw; }
    }
    g_clt_buf[g_clt_pos] = clt_raw;
    g_clt_pos = static_cast<uint8_t>((g_clt_pos + 1u) & 0x7u);

    g_iat_buf[g_iat_pos] = iat_raw;
    g_iat_pos = static_cast<uint8_t>((g_iat_pos + 1u) & 0x7u);

    if (g_bench_clt_iat) {
        // Banco HIL: sensores físicos ausentes — força valores válidos e limpa
        // ALL faults para que não acionem limp mode (rev-cut a 3000 RPM).
        for (auto& f : g_fault) { f.active = false; f.consecutive_bad = 0u; }
        g_data_staging.fault_bits = 0u;
        g_data_staging.clt_degc_x10 = g_bench_clt_x10;
        g_data_staging.iat_degc_x10 = g_bench_iat_x10;
    } else {
        apply_fault(SensorId::CLT, clt_raw);
        apply_fault(SensorId::IAT, iat_raw);

        const uint16_t clt_avg = avg_n(g_clt_buf, 8);
        const uint16_t iat_avg = avg_n(g_iat_buf, 8);

        g_data_staging.clt_degc_x10 = g_fault[static_cast<uint8_t>(SensorId::CLT)].active
                              ? kFallbackCltDegcX10
                              : lut128(g_clt_table, clt_avg);
        g_data_staging.iat_degc_x10 = g_fault[static_cast<uint8_t>(SensorId::IAT)].active
                              ? kFallbackIatDegcX10
                              : lut128(g_iat_table, iat_avg);
    }

    // VBATT tem canal próprio (PC3/INP13, bloco 7 do plano da placa v1) e já não
    // divide o pino com o ETB_TPS2 — deixa de depender de `g_etb_harness_present`,
    // que antes fixava 12000 mV com o chicote do ETB ligado. Isso importa porque
    // `corr_vbatt()` e `dwell_ms_x10_from_vbatt_rpm()` consomem este valor: num
    // cranking real a bateria cai a 9-10 V, e o literal subestimava o dead-time do
    // injetor e encurtava o dwell exatamente quando falta energia.
    // Em bancada não há divisor em PC3 — o pino flutua e leria lixo —, por isso o
    // modo de bancada continua a fixar 12000 mV.
    if (g_bench_clt_iat) {
        g_data_staging.vbatt_mv = 12000u;
        g_data_staging.vbatt_fault = false;
    } else {
        const uint16_t vbatt_mv =
            vbatt_raw_to_mv(ems::hal::adc_secondary_read(ems::hal::AdcSecondaryChannel::VBATT));
        // 0 (divisor aberto) ou > 18 V não dizem a tensão real: vale o nominal e sobe a falha.
        // Queda real (0 < mv < 6 V, cranking) é leitura válida: fica crua na telemetria e
        // não é falha; dwell e dead time prendem em 6 V via `vbatt_safe_mv()` em engine_calc.
        const bool vbatt_unreliable = (vbatt_mv == 0u) || (vbatt_mv > kVbattMaxMv);
        g_data_staging.vbatt_mv = vbatt_unreliable ? kVbattNominalMv : vbatt_mv;
        g_data_staging.vbatt_fault = vbatt_unreliable;
    }

    commit_sensor_snapshot();
}

void sensors_maf_freq_capture_isr(uint16_t period_ticks) noexcept {
    g_maf_period_buf[g_maf_period_pos] = period_ticks;
    g_maf_period_pos = static_cast<uint8_t>((g_maf_period_pos + 1u) & 0x3u);
}

void sensors_set_tps_cal(uint16_t raw_min, uint16_t raw_max) noexcept {
    g_tps_raw_min = raw_min;
    g_tps_raw_max = raw_max;
    g_tps_pct_cache_valid = false;
}

void sensors_set_app_cal(uint16_t app1_min, uint16_t app1_max,
                         uint16_t app2_min, uint16_t app2_max) noexcept {
    g_app1_raw_min = app1_min;
    g_app1_raw_max = app1_max;
    g_app2_raw_min = app2_min;
    g_app2_raw_max = app2_max;
}

void sensors_set_etb_tps_cal(uint16_t tps1_min, uint16_t tps1_max,
                             uint16_t tps2_min, uint16_t tps2_max) noexcept {
    g_etb_tps1_raw_min = tps1_min;
    g_etb_tps1_raw_max = tps1_max;
    g_etb_tps2_raw_min = tps2_min;
    g_etb_tps2_raw_max = tps2_max;
}

void sensors_set_plausibility(uint16_t app_max_delta_pct_x10,
                              uint16_t etb_max_delta_pct_x10) noexcept {
    g_app_max_delta_pct_x10 = app_max_delta_pct_x10;
    g_etb_max_delta_pct_x10 = etb_max_delta_pct_x10;
}

void sensors_set_etb_harness_present(bool present) noexcept {
    g_etb_harness_present = present;
}

void sensors_set_bench_clt_iat(bool enable,
                               int16_t clt_degc_x10,
                               int16_t iat_degc_x10) noexcept {
    g_bench_clt_iat = enable;
    g_bench_clt_x10 = clt_degc_x10;
    g_bench_iat_x10 = iat_degc_x10;
    // MAP/TPS bench defaults: 35kPa idle vacuum, 3% TPS
    g_bench_map_bar_x1000 = 350u;
    g_bench_tps_pct_x10   = 30u;
}

bool sensors_is_bench_mode() noexcept {
    return g_bench_clt_iat;
}

void sensors_set_range(SensorId id, SensorRange range) noexcept {
    g_fault[static_cast<uint8_t>(id)].range = range;
}

SensorData sensors_get() noexcept {
    // Double buffering: lê do buffer committed. A ISR do dente pode commitar no meio da cópia
    // campo a campo (MAP de uma amostra com CLT de outra): cópia sob seção crítica curta.
    ems::hal::CriticalSectionGuard guard;
    SensorData out;
    out.map_bar_x1000         = g_data_committed.map_bar_x1000;
    out.maf_gps_x100        = g_data_committed.maf_gps_x100;
    out.tps_pct_x10         = g_data_committed.tps_pct_x10;
    out.clt_degc_x10        = g_data_committed.clt_degc_x10;
    out.iat_degc_x10        = g_data_committed.iat_degc_x10;
    out.fuel_press_bar_x1000  = g_data_committed.fuel_press_bar_x1000;
    out.oil_press_bar_x1000   = g_data_committed.oil_press_bar_x1000;
    out.vbatt_mv            = g_data_committed.vbatt_mv;
    out.vbatt_fault         = g_data_committed.vbatt_fault;
    out.fault_bits          = g_data_committed.fault_bits;
    out.app1_pct_x10        = g_data_committed.app1_pct_x10;
    out.app2_pct_x10        = g_data_committed.app2_pct_x10;
    out.app_pct_x10         = g_data_committed.app_pct_x10;
    out.etb_tps1_pct_x10    = g_data_committed.etb_tps1_pct_x10;
    out.etb_tps2_pct_x10    = g_data_committed.etb_tps2_pct_x10;
    out.etb_tps_pct_x10     = g_data_committed.etb_tps_pct_x10;
    out.throttle_fault_bits = g_data_committed.throttle_fault_bits;
    out.an1_raw             = g_data_committed.an1_raw;
    out.an2_raw             = g_data_committed.an2_raw;
    out.an3_raw             = g_data_committed.an3_raw;
    out.an4_raw             = g_data_committed.an4_raw;
    return out;
}

namespace {
// NTC: monótona (não estrita: os extremos podem saturar), amplitude mínima e faixa física.
bool ntc_curve_valid(const int16_t* c) noexcept {
    constexpr int16_t kMin = -600;   // -60 °C
    constexpr int16_t kMax = 2500;   // 250 °C
    constexpr int32_t kMinSpan = 500; // 50 °C
    bool up = true;
    bool down = true;
    for (uint8_t i = 0u; i < kNtcCurvePoints; ++i) {
        if (c[i] < kMin || c[i] > kMax) { return false; }
        if (i != 0u) {
            if (c[i] < c[i - 1u]) { up = false; }
            if (c[i] > c[i - 1u]) { down = false; }
        }
    }
    const int32_t span = static_cast<int32_t>(c[kNtcCurvePoints - 1u]) - c[0];
    return (up || down) && (span >= kMinSpan || -span >= kMinSpan);
}
}  // namespace

namespace {
bool pressure_cal_valid(const PressureCal& c) noexcept {
    return c.raw_a < c.raw_b && c.raw_b <= 4095u &&
           c.bar_a_x1000 < c.bar_b_x1000 && c.bar_b_x1000 <= 20000u;
}
}  // namespace

bool sensors_set_pressure_cal(const PressureCal& fuel, const PressureCal& oil) noexcept {
    if (!pressure_cal_valid(fuel) || !pressure_cal_valid(oil)) { return false; }
    g_fuel_cal = fuel;
    g_oil_cal = oil;
    return true;
}

void sensors_get_pressure_cal(PressureCal& fuel, PressureCal& oil) noexcept {
    fuel = g_fuel_cal;
    oil = g_oil_cal;
}

void sensors_reset_pressure_cal() noexcept {
    g_fuel_cal = PressureCal{0u, 0u, 4095u, 2500u};
    g_oil_cal = PressureCal{0u, 0u, 4095u, 2500u};
}

bool sensors_set_ntc_curves(const int16_t* clt_x10, const int16_t* iat_x10) noexcept {
    if (clt_x10 == nullptr || iat_x10 == nullptr) { return false; }
    if (!ntc_curve_valid(clt_x10) || !ntc_curve_valid(iat_x10)) { return false; }
    for (uint8_t i = 0u; i < kNtcCurvePoints; ++i) {
        g_clt_table[i] = clt_x10[i];
        g_iat_table[i] = iat_x10[i];
    }
    g_ntc_curves_loaded = true;
    return true;
}

void sensors_get_ntc_curves(int16_t* clt_x10, int16_t* iat_x10) noexcept {
    for (uint8_t i = 0u; i < kNtcCurvePoints; ++i) {
        if (clt_x10 != nullptr) { clt_x10[i] = g_clt_table[i]; }
        if (iat_x10 != nullptr) { iat_x10[i] = g_iat_table[i]; }
    }
}

void sensors_reset_ntc_curves() noexcept {
    g_ntc_curves_loaded = false;
    init_tables();
}

#if defined(EMS_HOST_TEST)
void sensors_test_reset() noexcept {
    reset_state();
}

void sensors_test_set_clt_table_entry(uint8_t idx, int16_t degc_x10) noexcept {
    if (idx < 128u) { g_clt_table[idx] = degc_x10; }
}

void sensors_test_set_iat_table_entry(uint8_t idx, int16_t degc_x10) noexcept {
    if (idx < 128u) { g_iat_table[idx] = degc_x10; }
}

void sensors_test_tick_100ms() noexcept {
    sensors_tick_100ms();
}
#endif

}  // namespace ems::drv
