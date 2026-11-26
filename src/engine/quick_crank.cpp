#include "hal/critical_section.h"
#include "engine/quick_crank.h"
#include "engine/calibration.h"
#include "engine/math_utils.h"
#include "drv/ckp.h"
#include "engine/fuel_calc.h"

#include <cstdint>

namespace {

struct P2 {
    int16_t x;
    uint16_t y;
};

constexpr uint16_t kCrankExitRpmMinX10 = 5000u;
constexpr uint16_t kCrankExitRpmMaxX10 = 12000u;
constexpr uint16_t kPrimePwMaxClampUs = 30000u;

constexpr P2 kCrankFuelMult[] = {
    {-400, 768},  // 3.00x
    {0, 614},     // 2.40x
    {200, 512},   // 2.00x
    {400, 435},   // 1.70x
    {700, 358},   // 1.40x
    {900, 320},   // 1.25x
    {1100, 294},  // 1.15x
};

constexpr P2 kAfterstartMultStart[] = {
    {-400, 346},  // 1.35x
    {0, 333},     // 1.30x
    {200, 320},   // 1.25x
    {400, 307},   // 1.20x
    {700, 294},   // 1.15x
    {900, 281},   // 1.10x
    {1100, 269},  // 1.05x
};

constexpr P2 kAfterstartDurationMs[] = {
    {-400, 2400},
    {0, 2000},
    {200, 1700},
    {400, 1400},
    {700, 1000},
    {900, 700},
    {1100, 500},
};

volatile bool g_prev_cranking = false;
volatile bool g_afterstart_active = false;
uint32_t g_afterstart_start_ms = 0u;
uint32_t g_afterstart_duration_ms = 0u;

// ── Estado do prime pulse (ISR-safe) ──────────────────────────────────────────
volatile uint8_t  g_prime_tooth_count = 0u;   ///< Dentes contados desde cranking
volatile bool     g_prime_done        = false; ///< Já disparado neste ciclo de partida
volatile bool     g_prime_pending     = false; ///< Sinaliza loop de fundo
volatile uint32_t g_prime_pw_us       = 0u;   ///< PW calculada para disparo
volatile bool     g_prime_tooth_flag  = false; ///< Dente visto desde o último quick_crank_update
uint32_t          g_prime_activity_ms = 0u;    ///< Último instante com dentes chegando
constexpr uint32_t kPrimeIdleResetMs  = 200u;  ///< Parado há tanto tempo: rearma o prime
// Par escrito pelo laço de fundo e lido na ISR do prime: volatile + publicação sob seção crítica
// (a ISR não pode ler CLT novo com dead time velho).
volatile int16_t  g_prime_clt_x10    = 900;   ///< CLT mais recente (do loop de fundo)
volatile uint16_t g_prime_dead_time_us = 900u; ///< Dead time mais recente, corr. por Vbatt

uint16_t interp_u16(const P2* table, uint8_t n, int16_t x) noexcept {
    if (x <= table[0].x) {
        return table[0].y;
    }
    if (x >= table[n - 1u].x) {
        return table[n - 1u].y;
    }
    for (uint8_t i = 0u; i < (n - 1u); ++i) {
        if (x <= table[i + 1u].x) {
            const int32_t x0 = table[i].x;
            const int32_t x1 = table[i + 1u].x;
            const int32_t y0 = table[i].y;
            const int32_t y1 = table[i + 1u].y;
            const int32_t dx = static_cast<int32_t>(x) - x0;
            const int32_t span = x1 - x0;
            return static_cast<uint16_t>(y0 + ((y1 - y0) * dx) / span);
        }
    }
    return table[n - 1u].y;
}

uint16_t sanitized_crank_exit_rpm_x10() noexcept {
    uint16_t exit_rpm = ems::engine::crank_exit_rpm_x10;
    if (exit_rpm < kCrankExitRpmMinX10) {
        exit_rpm = kCrankExitRpmMinX10;
    }
    if (exit_rpm > kCrankExitRpmMaxX10) {
        exit_rpm = kCrankExitRpmMaxX10;
    }
    return exit_rpm;
}

uint16_t sanitized_crank_enter_rpm_x10() noexcept {
    uint16_t enter_rpm = ems::engine::crank_enter_rpm_x10;
    if (enter_rpm < 1000u) {
        enter_rpm = 1000u;
    }
    const uint16_t exit_rpm = sanitized_crank_exit_rpm_x10();
    // SPK-6: enter tem de ficar abaixo de exit por uma margem — enter==exit colapsava
    // a histerese e o crank chatterava a cada 2 ms no rpm de fronteira (spark alternava
    // crank/tabela, fuel alternava mult crank/running). 50 x10 = 5 RPM de banda mínima.
    constexpr uint16_t kCrankHystMarginX10 = 50u;
    const uint16_t enter_ceiling = (exit_rpm > kCrankHystMarginX10)
        ? static_cast<uint16_t>(exit_rpm - kCrankHystMarginX10) : 0u;
    if (enter_rpm > enter_ceiling) {
        enter_rpm = enter_ceiling;
    }
    return enter_rpm;
}

bool detect_cranking(uint32_t rpm_x10, bool sync_available) noexcept {
    if (!sync_available || rpm_x10 == 0u) {
        return false;
    }
    if (g_prev_cranking) {
        return rpm_x10 < sanitized_crank_exit_rpm_x10();
    }
    return rpm_x10 <= sanitized_crank_enter_rpm_x10();
}

uint8_t sanitized_prime_tooth() noexcept {
    const uint16_t tooth = ems::engine::crank_prime_tooth;
    if (tooth < 1u) {
        return 1u;
    }
    if (tooth > 20u) {
        return 20u;
    }
    return static_cast<uint8_t>(tooth);
}

uint16_t sanitized_prime_max_pw_us() noexcept {
    const uint16_t max_pw = ems::engine::crank_prime_max_pw_us;
    if (max_pw < 1000u) {
        return 1000u;
    }
    if (max_pw > kPrimePwMaxClampUs) {
        return kPrimePwMaxClampUs;
    }
    return max_pw;
}

uint16_t afterstart_mult_x256(uint32_t now_ms, int16_t clt_x10) noexcept {
    if (g_afterstart_duration_ms == 0u) {
        return 256u;
    }
    const uint32_t elapsed = now_ms - g_afterstart_start_ms;
    if (elapsed >= g_afterstart_duration_ms) {
        return 256u;
    }
    const uint16_t start = interp_u16(
        kAfterstartMultStart,
        static_cast<uint8_t>(sizeof(kAfterstartMultStart) / sizeof(kAfterstartMultStart[0])),
        clt_x10);
    const uint32_t decay = static_cast<uint32_t>(start - 256u) * elapsed;
    const uint32_t mult = static_cast<uint32_t>(start) - (decay / g_afterstart_duration_ms);
    return static_cast<uint16_t>(ems::engine::clamp_u32(mult, 256u, 512u));
}

static inline void enter_critical() noexcept {
    ems::hal::critical_enter();
}

static inline void exit_critical() noexcept {
    ems::hal::critical_exit();
}

}  // namespace

// ── Override do hook de dente (ISR de CKP, prioridade 1) ────────────────────
// Conta os primeiros dentes recebidos durante cranking.
// Quando o dente-alvo chega, calcula a PW e sinaliza o loop de fundo via
// g_prime_pending. Não requer sincronização — opera em qualquer SyncState.
namespace ems::drv {

void prime_on_tooth(const CkpSnapshot& snap) noexcept {
    using namespace ems::engine;  // acessa g_prime_* e constantes

    g_prime_tooth_flag = true;  // há dentes chegando: quick_crank_update não reseta o prime
    if (g_prime_done) { return; }

    // Só conta enquanto RPM indica cranking. Deriva do período de dente cru:
    // snap.rpm_x10 é gated por sync (0 até ao primeiro gap) e o prime dispara
    // de propósito nos primeiros dentes, ANTES de haver referência angular.
    // rpm_x10 = 600e9 / (60 dentes × period_ns) × 10 = 1e10 / period_ns.
    const uint32_t period_ns = snap.tooth_period_ns;
    if (period_ns == 0u) { return; }
    constexpr uint64_t kRpmX10TimesPeriodNs = 10000000000ull;   // rpm_x10 = 1e10 / period_ns (60 dentes/volta)
    const uint32_t raw_rpm_x10 = static_cast<uint32_t>(kRpmX10TimesPeriodNs / period_ns);
    if (raw_rpm_x10 == 0u || raw_rpm_x10 >= sanitized_crank_exit_rpm_x10()) { return; }

    ++g_prime_tooth_count;
    
    // FIX P1 (BUG-8): Resetar contador se ultrapassar o dente alvo sem disparar
    // Previne que falha na partida anterior impeça prime pulse na próxima tentativa
    const uint8_t target_tooth = sanitized_prime_tooth();
    if (g_prime_tooth_count > target_tooth + 5u) {
        // Ultrapassou o dente alvo com margem de segurança — reseta para próxima tentativa
        g_prime_tooth_count = 0u;
        g_prime_done = false;
        return;
    }
    
    if (g_prime_tooth_count < target_tooth) { return; }

    // Dente-alvo: calcula PW usando a tabela de enriquecimento de cranking,
    // CLT e dead time mais recentes atualizados pelo loop de fundo.
    const uint32_t mult = interp_u16(
        kCrankFuelMult,
        static_cast<uint8_t>(sizeof(kCrankFuelMult) / sizeof(kCrankFuelMult[0])),
        g_prime_clt_x10);
    // REQ_FUEL from the configured engine (NVM), not the compile-time default.
    uint32_t pw = ((ems::engine::default_req_fuel_us() * static_cast<uint32_t>(mult)) >> 8u) +
        static_cast<uint32_t>(g_prime_dead_time_us);
    const uint16_t prime_max_pw_us = sanitized_prime_max_pw_us();
    if (pw > prime_max_pw_us) { pw = prime_max_pw_us; }

    g_prime_pw_us  = pw;
    g_prime_pending = true;
    g_prime_done   = true;
}

}  // namespace ems::drv

namespace ems::engine {

// Flood-clear APP threshold (pct×10). 700 = 70% pedal/TPS during crank → cut fuel.
uint16_t crank_flood_tps_x10 = 700u;

void quick_crank_reset() noexcept {
    g_prev_cranking = false;
    g_afterstart_active = false;
    g_afterstart_start_ms = 0u;
    g_afterstart_duration_ms = 0u;
    g_prime_tooth_count = 0u;
    g_prime_done        = false;
    g_prime_pending     = false;
    g_prime_pw_us       = 0u;
}

QuickCrankOutput quick_crank_update(uint32_t now_ms,
                                    uint32_t rpm_x10,
                                    bool sync_available,
                                    int16_t clt_x10,
                                    int16_t base_spark_deg) noexcept {
    QuickCrankOutput out{};
    out.spark_deg = base_spark_deg;
    out.fuel_mult_x256 = 256u;
    out.min_pw_us = 0u;
    out.prime_pw_us = g_prime_pw_us;  // informativo — disparo é feito via consume_prime()

    const bool cranking = detect_cranking(rpm_x10, sync_available);
    out.cranking = cranking;

    // rpm_x10 vale 0 até o primeiro gap (e em qualquer perda de sync): resetar o prime a cada
    // tick de 2 ms impedia a contagem de chegar ao 5º dente e, em um flap de sync durante a
    // partida, rearmava o prime. Só reseta com o virabrequim realmente parado.
    if (g_prime_tooth_flag) {
        g_prime_tooth_flag = false;
        g_prime_activity_ms = now_ms;
    }
    if (rpm_x10 == 0u && (now_ms - g_prime_activity_ms) >= kPrimeIdleResetMs) {
        // SPK-9: sob secção crítica — o ISR pode estar a publicar g_prime_pending.
        ems::hal::CriticalSectionGuard guard;
        g_prime_tooth_count = 0u;
        g_prime_done = false;
        g_prime_pending = false;
        g_prime_pw_us = 0u;
    }

    // SPK-9: rearma na borda de descida do cranking (motor parou após o arranque).
    // Rearranque rápido (< kPrimeIdleResetMs) tinha g_prime_done preso e ficava sem
    // prime na segunda tentativa; a borda de cranking rearma de imediato.
    if (g_prev_cranking && !cranking) {
        ems::hal::CriticalSectionGuard guard;
        g_prime_tooth_count = 0u;
        g_prime_done = false;
        g_prime_pending = false;
        g_prime_pw_us = 0u;
    }

    if (cranking) {
        out.spark_deg = crank_spark_deg;
        out.min_pw_us = crank_min_pw_us;
        out.fuel_mult_x256 = interp_u16(
            kCrankFuelMult,
            static_cast<uint8_t>(sizeof(kCrankFuelMult) / sizeof(kCrankFuelMult[0])),
            clt_x10);
        g_afterstart_duration_ms = 0u;
    } else {
        if (g_prev_cranking && rpm_x10 >= sanitized_crank_exit_rpm_x10()) {
            g_afterstart_start_ms = now_ms;
            g_afterstart_duration_ms = interp_u16(
                kAfterstartDurationMs,
                static_cast<uint8_t>(sizeof(kAfterstartDurationMs) / sizeof(kAfterstartDurationMs[0])),
                clt_x10);
        }
        const uint16_t as_mult = afterstart_mult_x256(now_ms, clt_x10);
        out.afterstart_active = (as_mult > 256u);
        out.fuel_mult_x256 = as_mult;
    }

    g_prev_cranking = cranking;
    g_afterstart_active = out.afterstart_active;
    return out;
}

uint32_t quick_crank_apply_pw_us(uint32_t base_pw_us,
                                 uint16_t fuel_mult_x256,
                                 uint32_t min_pw_us) noexcept {
    uint32_t out = static_cast<uint32_t>(
        (static_cast<uint64_t>(base_pw_us) * fuel_mult_x256) / 256u);
    if (out < min_pw_us) {
        out = min_pw_us;
    }
    if (out > 100000u) {
        out = 100000u;
    }
    return out;
}

uint32_t quick_crank_flow_us(const QuickCrankOutput& qc, uint32_t running_flow_us) noexcept {
    const uint32_t base = qc.cranking ? default_req_fuel_us() : running_flow_us;
    return quick_crank_apply_pw_us(base, qc.fuel_mult_x256, qc.min_pw_us);
}

void quick_crank_set_prime_context(int16_t clt_x10, uint16_t dead_time_us) noexcept {
    // O par é lido junto na ISR do prime: publica os dois campos sob seção crítica (Cortex-M33).
    ems::hal::CriticalSectionGuard guard;
    g_prime_clt_x10 = clt_x10;
    g_prime_dead_time_us = dead_time_us;
}

void quick_crank_set_clt(int16_t clt_x10) noexcept {
    // Mantém compatibilidade com chamadas antigas.
    ems::hal::CriticalSectionGuard guard;
    g_prime_clt_x10 = clt_x10;
}

uint32_t quick_crank_consume_prime() noexcept {
    enter_critical();
    uint32_t pw = 0u;
    if (g_prime_pending) {
        pw = g_prime_pw_us;
        g_prime_pending = false;
    }
    exit_critical();
    return pw;
}

bool is_cranking() noexcept {
    return g_prev_cranking;
}

bool is_afterstart() noexcept {
    return g_afterstart_active;
}

bool crank_flood_clear_active(uint16_t app_pct_x10) noexcept {
    if (!g_prev_cranking) {
        return false;
    }
    uint16_t thr = crank_flood_tps_x10;
    if (thr < 200u) {
        thr = 200u;  // never below 20% — avoid noise trips
    }
    if (thr > 1000u) {
        thr = 1000u;
    }
    return app_pct_x10 >= thr;
}

}  // namespace ems::engine
