/**
 * @file hal/stm32h562/flash.cpp
 * @brief Emulação de EEPROM via Flash Bank2 para STM32H562RGT6
 *
 * Layout da Flash Bank2 (base 0x08080000 — H562RG = 1MB, 512K/bank):
 *   Setor 0 (0x08080000, 8 KB): LTFT map + Knock map (página quente)
 *   Setor 1 (0x08082000, 8 KB): Calibração página 0 (512 bytes)
 *   Setor 2 (0x08084000, 8 KB): Calibração página 1 (256 bytes)
 *   Setor 3 (0x08086000, 8 KB): Calibração página 2 (256 bytes)
 *   Setores 4-6: Calibração páginas 3-5
 *   Setor 7 (page 6, ETB/xtau), 8 (page 7, dwell 2D/pedal), 9 (page 8, boost),
 *   10 (page 9, eixos), 12 (page 10, curvas NTC; 11 = scratch): ver kSectorCal* abaixo
 *   Cada página termina com um rodapé BEGIN/END+CRC nos últimos 32 B do setor
 *   (hal/cal_trailer.h).
 *
 * Emulação de SRAM:
 *   LTFT e knock maps usam buffer em SRAM (g_ltft_ram / g_knock_ram)
 *   e escrevemos na Flash periodicamente (quando dirty bit ativo).
 *
 * Procedimento de escrita:
 *   1. Aguardar BSY
 *   2. Desbloquear Flash Bank2 (KEYR2 com sequência)
 *   3. Apagar setor (SER + SNB + STRT)
 *   4. Programar em quad-words de 128 bits (PG mode)
 *   5. Re-travar
 */

#include "hal/flash.h"
#include "hal/cal_trailer.h"
#include "hal/crc32.h"
#include "hal/critical_section.h"
#include "hal/etb_driver.h"
#include "hal/nvm_scratch.h"
#include "hal/system.h"
#include <cstring>

static uint32_t etb_cal_crc32(const ems::hal::EtbCalRecord& rec) noexcept {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&rec);
    const uint16_t sz = static_cast<uint16_t>(sizeof(rec) - sizeof(rec.crc32));
    return ems::hal::crc32_calc(p, sz);
}

static bool etb_cal_record_ok(const ems::hal::EtbCalRecord& rec) noexcept {
    return rec.magic == ems::hal::ETB_CAL_RECORD_MAGIC &&
           rec.version == ems::hal::ETB_CAL_RECORD_VERSION &&
           rec.crc32 == etb_cal_crc32(rec);
}

namespace ems::hal {

// Pura e compilada em ambos os alvos (target + host-test): o gate de layout
// do setor adaptativo é testável alimentando imagens sintéticas.
uint32_t nvm_adaptive_maps_crc(const uint8_t* sector) noexcept {
    if (sector == nullptr) { return 0u; }
    return crc32_calc(sector, kNvmOffLayoutMagic);
}

bool nvm_adaptive_sector_valid(const uint8_t* sector) noexcept {
    if (sector == nullptr) { return false; }
    uint32_t magic = 0u;
    // memcpy: o offset é 16-alinhado, mas não assumir alinhamento do buffer.
    __builtin_memcpy(&magic, sector + kNvmOffLayoutMagic, sizeof(magic));
    if (magic != kNvmLayoutMagic) { return false; }
    uint32_t stored_crc = 0u;
    __builtin_memcpy(&stored_crc, sector + kNvmOffMapsCrc, sizeof(stored_crc));
    return stored_crc == nvm_adaptive_maps_crc(sector);
}

// Stamp magic + maps CRC into a sector image (payload must already be filled).
inline void nvm_stamp_adaptive_header(uint8_t* sector) noexcept {
    if (sector == nullptr) { return; }
    uint32_t magic = kNvmLayoutMagic;
    __builtin_memcpy(sector + kNvmOffLayoutMagic, &magic, sizeof(magic));
    const uint32_t crc = nvm_adaptive_maps_crc(sector);
    __builtin_memcpy(sector + kNvmOffMapsCrc, &crc, sizeof(crc));
}

}  // namespace ems::hal

#ifndef EMS_HOST_TEST

#include "hal/regs.h"

// ── Buffers SRAM para LTFT e Knock maps ─────────────────────────────────────
// Espelham os dados da Flash; modificados em RAM e flushed periodicamente.
// Layout do Setor 0: ver kNvmOff* em flash.h (offsets derivados das dimensões).
static int8_t  g_ltft_ram[ems::hal::kNvmLtftDim][ems::hal::kNvmLtftDim] = {};
static int8_t  g_knock_ram[8][8]  = {};     // 8×8 fixo (por-cilindro, não segue o grid)
static int8_t  g_ltft_add_ram[ems::hal::kNvmLtftAddDim][ems::hal::kNvmLtftAddDim] = {};  // 50µs/count
static bool    g_ltft_dirty     = false;
static bool    g_knock_dirty    = false;
static bool    g_ltft_add_dirty = false;
static uint32_t g_nvm_now_ms              = 0u;
static uint32_t g_last_adaptive_flush_ms  = 0u;
static bool     g_adaptive_flush_asap     = false;
// True while nvm_flush_adaptive_maps SM holds sector 0 (erase/program in flight).
static bool     g_sector0_flush_active    = false;
// EtbCalRecord: shadow no setor 0 (co-escrito com os mapas), nunca erase próprio.
// pack só sobrepõe o registro quando o shadow é válido (magic ok), senão a
// cópia da flash é preservada.
static ems::hal::EtbCalRecord g_etbcal_ram{};
static bool g_etbcal_dirty = false;

// ── Endereços dos setores Bank2 ───────────────────────────────────────────────
static constexpr uint32_t kSectorLtft  = 0u;   // Setor 0: LTFT + knock
static constexpr uint32_t kSectorCal0  = 1u;   // Setor 1: Cal page 0
static constexpr uint32_t kSectorCal1  = 2u;   // Setor 2: Cal page 1
static constexpr uint32_t kSectorCal2  = 3u;   // Setor 3: Cal page 2
static constexpr uint32_t kSectorCal6  = 7u;   // Setor 7: Cal page 6 (ETB)
static constexpr uint32_t kSectorCal7  = 8u;   // Setor 8: Cal page 7 (Pedal map)
static constexpr uint32_t kSectorCal8  = 9u;   // Setor 9: Cal page 8 (Boost map)
static constexpr uint32_t kSectorCal9  = 10u;  // Setor 10: Cal page 9 (eixos tabela)
static constexpr uint32_t kSectorCal10 = 12u;  // Setor 12: Cal page 10 (curvas NTC CLT/IAT)
static constexpr uint32_t kSectorScratch = 11u;  // Setor 11: scratch da operação sacrificial do boot (nada mais usa)

static constexpr uint32_t kBank2Base   = FLASH_BANK2_BASE;
static constexpr uint32_t kSectorSize  = FLASH_SECTOR_SIZE;

// Chaves de desbloqueio da Flash (RM0481 §7.4)
static constexpr uint32_t kFlashKey1 = 0x45670123u;
static constexpr uint32_t kFlashKey2 = 0xCDEF89ABu;
static constexpr uint32_t kFlashErrorMask = FLASH_SR_PGSERR | FLASH_SR_WRPERR;
static constexpr uint32_t kFlashBusyMask = FLASH_SR_BSY | FLASH_SR_WBNE | FLASH_SR_DBNE;
static constexpr uint32_t kFlashWordsPerStep = 16u;
static volatile uint32_t g_flash_wait_timeouts = 0u;

// ── Funções auxiliares ───────────────────────────────────────────────────────

// ICACHE ligado + escrita na região de Flash = erro de barramento (RM0481 §8.4.5), e um cache ligado
// poderia servir dado obsoleto depois do erase/program. Todo caminho de escrita (bloqueante, boot e o
// flush não bloqueante, que atravessa várias voltas do laço) passa por unlock ... lock, então o cache fica
// desligado exatamente nesse intervalo. Desligar invalida; religar espera o fim da invalidação.
static bool g_icache_suspended = false;
static bool g_icache_was_on = false;

static void flash_unlock_bank2() noexcept {
    if (!g_icache_suspended) {
        g_icache_was_on = icache_suspend();
        g_icache_suspended = true;
    }
    if (FLASH_NSCR & FLASH_CR_LOCK) {
        FLASH_NSKEYR = kFlashKey1;
        FLASH_NSKEYR = kFlashKey2;
    }
}

static void flash_lock_bank2() noexcept {
    FLASH_NSCR |= FLASH_CR_LOCK;
    if (g_icache_suspended) {
        icache_resume(g_icache_was_on);
        g_icache_suspended = false;
    }
}

// Timeout defensivo: evita busy-wait infinito se hardware de flash falhar.
// ~300k iterações ≈ vários ms de margem para operações de erase/program.
static constexpr uint32_t kFlashWaitTimeout = 300000u;

// Ponto de serviço do burn BLOQUEANTE (nvm_save_calibration): o laço principal fica parado
// durante erase+program, então o firmware implementa este hook (main_stm32.cpp) para rodar
// os watchdogs de dwell/injetor e alimentar o IWDG. Fraco = no-op em host e em testes.
// Chamado após o erase e após cada quad-word. Só o burn bloqueante usa flash_write_words.
extern "C" __attribute__((weak)) void nvm_burn_service_hook() noexcept {}
// Ligado só dentro de nvm_save_calibration: no boot (operação sacrificial) o ecu_sched ainda não foi
// inicializado e o hook não deve rodar.
static bool g_burn_service_on = false;
static inline void burn_service() noexcept { if (g_burn_service_on) { nvm_burn_service_hook(); } }

static bool flash_wait_ready() noexcept {
    for (uint32_t i = 0u; i < kFlashWaitTimeout; ++i) {
        if ((FLASH_NSSR & kFlashBusyMask) == 0u) { return true; }
    }
    // Timeout: contabiliza e avisa o caller (false) — antes seguia como se estivesse pronto e
    // um erase ainda em curso era reportado como sucesso.
    ++g_flash_wait_timeouts;
    return false;
}

static bool flash_erase_sector(uint32_t sector_num) noexcept {
    // Flash ainda ocupada (timeout): não dispara o erase por cima de uma operação em curso.
    if (!flash_wait_ready()) { return false; }
    FLASH_NSCCR = 0xFFFFFFFFu;  // limpa todos os flags de erro

    // BKSEL=1: toda a calibração vive no Bank2 (0x08080000+); sector_num é
    // relativo ao banco (0-63), igual em ambos os bancos — só o bit BKSEL
    // desambigua qual metade física da flash o número de sector referencia.
    FLASH_NSCR = FLASH_CR_SER
              | FLASH_CR_BKSEL
              | ((sector_num << FLASH_CR_SNB_SHIFT) & FLASH_CR_SNB_MASK)
              | FLASH_CR_STRT;

    const bool idle = flash_wait_ready();
    FLASH_NSCR &= ~(FLASH_CR_SER | FLASH_CR_BKSEL | FLASH_CR_SNB_MASK);
    burn_service();  // erase terminou: serve watchdogs/IWDG antes de programar

    return idle && (FLASH_NSSR & kFlashErrorMask) == 0u;
}

// STM32H5 (RM0481): a Flash programa-se em "flash words" de 128 bits
// (4×32-bit). O write buffer interno (SR.WBNE/DBNE) só comita as 4 palavras
// para a célula não-volátil quando chegam em sucessão imediata; fazer
// flash_wait_ready() (poll de BSY/WBNE/DBNE) ENTRE palavras do MESMO
// quad-word deixa o buffer preso — BSY nunca chega a subir porque a escrita
// nunca se completa, o timeout defensivo de flash_wait_ready() expira e
// "segue em frente" sem erro reportado (nenhum bit de kFlashErrorMask é
// setado), então flash_write_words devolve true mas os dados nunca saem do
// buffer volátil: sobrevive a leituras da mesma sessão (RAM/SRAM cache) mas
// perde-se num power-cycle. Corresponde exactamente a FLASH_Program_QuadWord
// do HAL oficial da ST (stm32h5xx_hal_flash.c), que também desabilita IRQs
// durante o loop das 4 palavras — uma ISR longa a meio do quad-word pode
// violar o timing exigido pelo write buffer.
// len_bytes DEVE ser múltiplo de 16 (4 words); ver nvm_save_calibration.
static bool flash_write_words(uint32_t dest_addr,
                              const uint8_t* src,
                              uint32_t len_bytes) noexcept {
    if (!flash_wait_ready()) { return false; }
    FLASH_NSCR |= FLASH_CR_PG;

    volatile uint32_t* dst32 = reinterpret_cast<volatile uint32_t*>(dest_addr);
    const uint32_t nwords = len_bytes / 4u;

    for (uint32_t qw = 0u; qw < nwords; qw += 4u) {
        const uint32_t n = (nwords - qw < 4u) ? (nwords - qw) : 4u;
        {
            // As (até) 4 palavras do quad-word em sucessão imediata, sem
            // poll de status nem IRQs no meio — só assim o hardware comita
            // o quad-word (ver comentário acima).
            ems::hal::CriticalSectionGuard guard;
            for (uint32_t i = 0u; i < n; ++i) {
                // memcpy: `src` pode não estar alinhado a 4 (cast para uint32_t* era UB).
                uint32_t w;
                std::memcpy(&w, src + (qw + i) * 4u, sizeof(w));
                dst32[qw + i] = w;
            }
        }
        const bool ready = flash_wait_ready();
        if (!ready || (FLASH_NSSR & kFlashErrorMask)) {
            FLASH_NSCR &= ~FLASH_CR_PG;
            return false;
        }
        burn_service();  // fora da seção crítica do quad-word, com PG ainda ativo
    }

    FLASH_NSCR &= ~FLASH_CR_PG;
    return true;
}

namespace ems::hal {

// ── LTFT map ─────────────────────────────────────────────────────────────────

bool nvm_write_ltft(uint8_t rpm_i, uint8_t load_i, int8_t val) noexcept {
    if (rpm_i >= kNvmLtftDim || load_i >= kNvmLtftDim) { return false; }
    if (g_ltft_ram[rpm_i][load_i] != val) {
        g_ltft_ram[rpm_i][load_i] = val;
        g_ltft_dirty = true;
    }
    return true;
}

int8_t nvm_read_ltft(uint8_t rpm_i, uint8_t load_i) noexcept {
    if (rpm_i >= kNvmLtftDim || load_i >= kNvmLtftDim) { return 0; }
    return g_ltft_ram[rpm_i][load_i];
}

bool nvm_load_adaptive_maps() noexcept {
    // Magic+CRC gate: setor apagado, layout antigo (LTF2), ou bit-rot nos
    // mapas → zera e marca dirty; o flush regrava LTF3 + CRC.
    const uint8_t* sector = reinterpret_cast<const uint8_t*>(kBank2Base);
    if (!nvm_adaptive_sector_valid(sector)) {
        std::memset(g_ltft_ram, 0, sizeof(g_ltft_ram));
        std::memset(g_knock_ram, 0, sizeof(g_knock_ram));
        std::memset(g_ltft_add_ram, 0, sizeof(g_ltft_add_ram));
        std::memset(&g_etbcal_ram, 0, sizeof(g_etbcal_ram));
        g_ltft_dirty     = true;
        g_knock_dirty    = true;
        g_ltft_add_dirty = true;
        g_etbcal_dirty   = false;
        return true;
    }

    std::memcpy(g_ltft_ram,
                reinterpret_cast<const void*>(kBank2Base + kNvmOffLtft),
                sizeof(g_ltft_ram));
    std::memcpy(g_knock_ram,
                reinterpret_cast<const void*>(kBank2Base + kNvmOffKnock),
                sizeof(g_knock_ram));
    std::memcpy(g_ltft_add_ram,
                reinterpret_cast<const void*>(kBank2Base + kNvmOffLtftAdd),
                sizeof(g_ltft_add_ram));
    std::memcpy(&g_etbcal_ram,
                reinterpret_cast<const void*>(kBank2Base + kNvmEtbCalOffset),
                sizeof(g_etbcal_ram));

    g_ltft_dirty     = false;
    g_knock_dirty    = false;
    g_ltft_add_dirty = false;
    g_etbcal_dirty   = false;
    return true;
}

bool nvm_write_ltft_add(uint8_t rpm_i, uint8_t load_i, int8_t val_50us) noexcept {
    if (rpm_i >= kNvmLtftAddDim || load_i >= kNvmLtftAddDim) { return false; }
    if (g_ltft_add_ram[rpm_i][load_i] != val_50us) {
        g_ltft_add_ram[rpm_i][load_i] = val_50us;
        g_ltft_add_dirty = true;
    }
    return true;
}

int8_t nvm_read_ltft_add(uint8_t rpm_i, uint8_t load_i) noexcept {
    if (rpm_i >= kNvmLtftAddDim || load_i >= kNvmLtftAddDim) { return 0; }
    return g_ltft_add_ram[rpm_i][load_i];
}

// ── Knock map ─────────────────────────────────────────────────────────────────

bool nvm_write_knock(uint8_t rpm_i, uint8_t load_i, int8_t retard_deci_deg) noexcept {
    if (rpm_i >= 8u || load_i >= 8u) { return false; }
    if (g_knock_ram[rpm_i][load_i] != retard_deci_deg) {
        g_knock_ram[rpm_i][load_i] = retard_deci_deg;
        g_knock_dirty = true;
    }
    return true;
}

int8_t nvm_read_knock(uint8_t rpm_i, uint8_t load_i) noexcept {
    if (rpm_i >= 8u || load_i >= 8u) { return 0; }
    return g_knock_ram[rpm_i][load_i];
}

void nvm_reset_knock_map() noexcept {
    std::memset(g_knock_ram, 0, sizeof(g_knock_ram));
    g_knock_dirty = true;
}

// ── Calibração (páginas) ──────────────────────────────────────────────────────

bool nvm_save_calibration(uint8_t page, const uint8_t* data, uint16_t len) noexcept {
    if (page > 10u || data == nullptr || len == 0u) { return false; }
    // Um flush adaptativo (máquina de estados não bloqueante) em andamento usa PG/SER e o
    // lock do banco 2: um burn no meio dele rearmava/limpava esses bits e deixava o setor 0
    // apagado pela metade. O chamador (UI) recebe falha e tenta de novo.
    if (g_sector0_flush_active) { return false; }

    const uint32_t sector = (page == 10u) ? kSectorCal10 :
                            (page == 9u) ? kSectorCal9 :
                            (page == 8u) ? kSectorCal8 :
                            (page == 7u) ? kSectorCal7 :
                            (page == 6u) ? kSectorCal6 : (kSectorCal0 + page);
    const uint32_t dest   = kBank2Base + sector * kSectorSize;

    // flash_write_words exige múltiplo de 16 (quad-word de 128 bits, ver
    // comentário no seu topo) — arredondar para cima ao verificar limites.
    const uint32_t len16 = (static_cast<uint32_t>(len) + 15u) & ~15u;
    if (len16 > kCalTrailerOffset) { return false; }   // últimos 32 B do setor = rodapé

    const uint32_t whole_len = static_cast<uint32_t>(len) & ~15u;
    const uint32_t tail_len = static_cast<uint32_t>(len) - whole_len;  // 0..15

    // O burn é síncrono: o slot do ETB não roda até ele terminar. Força a ponte H a PWM 0
    // (mola de limp-home) em vez de deixá-la segurando o último duty; é essa condição que
    // permite ao hook alimentar o IWDG durante o burn (o kick do laço principal só ocorre
    // com o slot do ETB vivo). O laço do ETB reaplica o PWM no próximo slot de 2 ms.
    etb_driver_shutdown();
    g_burn_service_on = true;

    flash_unlock_bank2();
    bool ok = flash_erase_sector(sector);
    // BEGIN antes dos dados, END (CRC) depois: ver hal/cal_trailer.h.
    if (ok) {
        const CalTrailerWords begin = cal_trailer_begin(len);
        ok = flash_write_words(dest + kCalTrailerOffset,
                               reinterpret_cast<const uint8_t*>(begin.w), 16u);
    }
    if (ok && whole_len != 0u) {
        ok = flash_write_words(dest, data, whole_len);
    }
    if (ok && tail_len != 0u) {
        alignas(4) uint8_t tail[16];
        std::memset(tail, 0xFFu, sizeof(tail));
        std::memcpy(tail, data + whole_len, tail_len);
        ok = flash_write_words(dest + whole_len, tail, sizeof(tail));
    }
    if (ok) {
        const CalTrailerWords end = cal_trailer_end(data, len);
        ok = flash_write_words(dest + kCalTrailerOffset + 16u,
                               reinterpret_cast<const uint8_t*>(end.w), 16u);
    }
    flash_lock_bank2();
    g_burn_service_on = false;
    // DIAG (2026-07-09): burn reportava OK mas não sobrevivia a power-cycle.
    // Suspeita: write buffer de 128 bits (WBNE/DBNE) do STM32H5 não é
    // forçado a comitar para NV storage nas mesmas condições em que
    // flash_wait_ready() considera "pronto". Readback imediato expõe
    // isto sem esperar por reboot — se falhar aqui, confirma a hipótese.
    if (ok) {
        ok = std::memcmp(reinterpret_cast<const void*>(dest), data, len) == 0;
    }
    return ok;
}

// ── Operação sacrificial do boot (errata ES0565 §2.2.33) ──────────────────────
static NvmBootOpDiag g_boot_op = {};

static bool boot_scratch_program(uint32_t base, uint32_t slot) noexcept {
    alignas(4) uint8_t word[kNvmScratchSlotBytes];
    std::memset(word, 0, sizeof(word));
    word[0] = 'S'; word[1] = 'C'; word[2] = 'R'; word[3] = 'T';
    word[4] = static_cast<uint8_t>(slot);
    word[5] = static_cast<uint8_t>(slot >> 8u);
    return flash_write_words(base + slot * kNvmScratchSlotBytes, word, sizeof(word));
}

void nvm_boot_first_op(bool power_on) noexcept {
    g_boot_op = NvmBootOpDiag{};
    if (!power_on) { return; }
    constexpr uint32_t kSlots = kSectorSize / kNvmScratchSlotBytes;
    const uint32_t base = kBank2Base + kSectorScratch * kSectorSize;

    // O 1º acesso de LEITURA a este setor num boot em que um power-cut interrompeu um program pode dar
    // erro de ECC (NMI -> reset). Por isso boot_reset_was_power_on() já limpou as flags: o reset seguinte
    // aparece como software e esta função sai logo acima, sem repetir a leitura.
    const int32_t next = nvm_scratch_next_slot(reinterpret_cast<const uint8_t*>(base), kSectorSize);

    g_boot_op.ran = 1u;
    flash_unlock_bank2();
    bool ok;
    uint32_t second_slot;
    const uint32_t t0 = ::micros();
    if (next < 0) {
        // Setor cheio: o próprio erase é a 1ª operação; depois recomeça no slot 0.
        g_boot_op.first_kind = 1u;
        ok = flash_erase_sector(kSectorScratch);
        g_boot_op.slot = 0u;
        second_slot = 0u;
    } else {
        ok = boot_scratch_program(base, static_cast<uint32_t>(next));
        g_boot_op.slot = static_cast<uint16_t>(next);
        second_slot = static_cast<uint32_t>(next) + 1u;
    }
    g_boot_op.first_us = ::micros() - t0;
    if (!ok) {
        g_boot_op.status = 1u;
        flash_lock_bank2();
        return;
    }
    // 2ª operação (controle da medição): se só a 1ª congela a Flash, second_us << first_us.
    if (second_slot < kSlots) {
        const uint32_t t1 = ::micros();
        ok = boot_scratch_program(base, second_slot);
        g_boot_op.second_us = ::micros() - t1;
        if (!ok) { g_boot_op.status = 2u; }
    }
    flash_lock_bank2();
}

NvmBootOpDiag nvm_boot_first_op_diag() noexcept { return g_boot_op; }

bool nvm_load_calibration(uint8_t page, uint8_t* data, uint16_t len) noexcept {
    if (page > 10u || data == nullptr || len == 0u) { return false; }

    const uint32_t sector = (page == 10u) ? kSectorCal10 :
                            (page == 9u) ? kSectorCal9 :
                            (page == 8u) ? kSectorCal8 :
                            (page == 7u) ? kSectorCal7 :
                            (page == 6u) ? kSectorCal6 : (kSectorCal0 + page);
    const uint32_t src    = kBank2Base + sector * kSectorSize;

    // Página gravada pela metade (queda de energia entre erase e fim) ou corrompida: recusa,
    // e o carregador mantém os defaults. Páginas antigas, sem rodapé, continuam aceitas.
    const CalTrailerState st = cal_trailer_check(reinterpret_cast<const uint8_t*>(src));
    if (st == CalTrailerState::INCOMPLETE || st == CalTrailerState::CORRUPT) {
        return false;
    }

    // Leitura direta da Flash (mapeada em memória)
    std::memcpy(data, reinterpret_cast<const void*>(src), len);
    return true;
}

// ── Flush LTFT + Knock para Flash ─────────────────────────────────────────────
// Poll do main (ex. 500 ms). Rate-limit: no máximo 1 erase/program completo
// por kMinAdaptiveFlushIntervalMs, salvo nvm_request_adaptive_flush_now().

void nvm_set_now_ms(uint32_t now_ms) noexcept {
    g_nvm_now_ms = now_ms;
}

void nvm_request_adaptive_flush_now() noexcept {
    g_adaptive_flush_asap = true;
}

bool nvm_adaptive_flush_active() noexcept {
    return g_sector0_flush_active;
}

bool nvm_adaptive_maps_dirty() noexcept {
    return g_ltft_dirty || g_knock_dirty || g_ltft_add_dirty || g_etbcal_dirty;
}

// Pack RAM maps + LTF3 header into sector_buf (full FLASH_SECTOR_SIZE).
static void pack_adaptive_sector(uint8_t* sector_buf) noexcept {
    std::memcpy(sector_buf,
                reinterpret_cast<const void*>(kBank2Base),
                FLASH_SECTOR_SIZE);
    std::memcpy(sector_buf + kNvmOffLtft,    g_ltft_ram,     sizeof(g_ltft_ram));
    std::memcpy(sector_buf + kNvmOffKnock,   g_knock_ram,    sizeof(g_knock_ram));
    std::memcpy(sector_buf + kNvmOffLtftAdd, g_ltft_add_ram, sizeof(g_ltft_add_ram));
    nvm_stamp_adaptive_header(sector_buf);
    std::memset(sector_buf + kNvmReservedOffset, 0, kNvmEtbCalOffset - kNvmReservedOffset);  // reserved
    if (etb_cal_record_ok(g_etbcal_ram)) {
        std::memcpy(sector_buf + kNvmEtbCalOffset, &g_etbcal_ram, sizeof(g_etbcal_ram));
    }
}

bool nvm_flush_adaptive_maps() noexcept {
    enum class FlushState : uint8_t {
        Idle,
        WaitErase,
        Program,
        WaitFinal,
    };
    static uint8_t sector_buf[FLASH_SECTOR_SIZE] = {};
    static FlushState state = FlushState::Idle;
    static uint32_t word_i = 0u;
    static uint32_t bsy_stall_count = 0u;  // FIX C8: detect permanently stuck BSY

    const auto fail = []() noexcept {
        FLASH_NSCR &= ~(FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_BKSEL | FLASH_CR_SNB_MASK);
        flash_lock_bank2();
        g_ltft_dirty     = true;
        g_knock_dirty    = true;
        g_ltft_add_dirty = true;
        g_etbcal_dirty   = etb_cal_record_ok(g_etbcal_ram);  // re-attempt se shadow válido
        g_sector0_flush_active = false;
        return false;
    };

    if (state == FlushState::Idle) {
        if (!g_ltft_dirty && !g_knock_dirty && !g_ltft_add_dirty && !g_etbcal_dirty) {
            return true;
        }

        // Rate-limit: adia flush se ainda dentro do intervalo (mantém dirty).
        if (!g_adaptive_flush_asap && g_last_adaptive_flush_ms != 0u) {
            const uint32_t age = g_nvm_now_ms - g_last_adaptive_flush_ms;
            if (age < kMinAdaptiveFlushIntervalMs) {
                return true;  // defer — main re-agenda no próximo tick
            }
        }
        g_adaptive_flush_asap = false;

        pack_adaptive_sector(sector_buf);
        g_ltft_dirty     = false;
        g_knock_dirty    = false;
        g_ltft_add_dirty = false;
        g_etbcal_dirty   = false;

        flash_unlock_bank2();
        FLASH_NSCCR = 0xFFFFFFFFu;
        FLASH_NSCR = FLASH_CR_SER
                  | FLASH_CR_BKSEL
                  | ((kSectorLtft << FLASH_CR_SNB_SHIFT) & FLASH_CR_SNB_MASK)
                  | FLASH_CR_STRT;
        g_sector0_flush_active = true;
        state = FlushState::WaitErase;
        return false;
    }

    if (FLASH_NSSR & kFlashBusyMask) { return false; }
    if (FLASH_NSSR & kFlashErrorMask) {
        state = FlushState::Idle;
        return fail();
    }

    if (state == FlushState::WaitErase) {
        FLASH_NSCR &= ~(FLASH_CR_SER | FLASH_CR_BKSEL | FLASH_CR_SNB_MASK);
        FLASH_NSCCR = 0xFFFFFFFFu;
        FLASH_NSCR |= FLASH_CR_PG;
        word_i = 0u;
        state = FlushState::Program;
    }

    if (state == FlushState::Program) {
        // DIAG (2026-07-09): escrever 1 palavra/iteração e verificar BSY antes
        // da SEGUINTE fazia o loop ler SR.WBNE=1 (buffer com 1-3 palavras do
        // quad-word ainda por completar) como "ocupado" — exactamente o
        // sintoma que o "FIX C8" abaixo mascarava (BSY nunca liberta,
        // word_i nunca avança) sem resolver a causa: as 4 palavras de um
        // flash-word de 128 bits têm de ser escritas em sucessão imediata,
        // sem poll de status entre elas (ver flash_write_words). kFlashWordsPerStep
        // é múltiplo de 4 — orçamento agora em quad-words, não em palavras soltas.
        volatile uint32_t* dst32 = reinterpret_cast<volatile uint32_t*>(kBank2Base);
        const uint32_t* src32 = reinterpret_cast<const uint32_t*>(sector_buf);
        const uint32_t nwords = sizeof(sector_buf) / sizeof(uint32_t);
        uint32_t budget_qw = kFlashWordsPerStep / 4u;
        while ((word_i < nwords) && (budget_qw-- != 0u)) {
            if (FLASH_NSSR & kFlashBusyMask) {
                // FIX C8: se BSY nunca limpar entre quad-words (ex.: hardware
                // preso), aborta e remarca dirty para o próximo ciclo tentar.
                constexpr uint32_t kBsyStallLimit = 50000u;
                if (++bsy_stall_count >= kBsyStallLimit) {
                    bsy_stall_count = 0u;
                    state = FlushState::Idle;
                    return fail();
                }
                return false;
            }
            bsy_stall_count = 0u;  // Reset on any successful progress
            if (FLASH_NSSR & kFlashErrorMask) {
                state = FlushState::Idle;
                return fail();
            }
            const uint32_t n = (nwords - word_i < 4u) ? (nwords - word_i) : 4u;
            {
                // As (até) 4 palavras do quad-word em sucessão imediata, sem
                // IRQs no meio (ver flash_write_words).
                ems::hal::CriticalSectionGuard guard;
                for (uint32_t i = 0u; i < n; ++i) {
                    dst32[word_i + i] = src32[word_i + i];
                }
            }
            word_i += n;
        }
        if (word_i < nwords) { return false; }
        state = FlushState::WaitFinal;
    }

    if (state == FlushState::WaitFinal) {
        if (FLASH_NSSR & kFlashBusyMask) { return false; }
        if (FLASH_NSSR & kFlashErrorMask) {
            state = FlushState::Idle;
            return fail();
        }
        FLASH_NSCR &= ~FLASH_CR_PG;
        // NVM-4: readback do setor gravado vs shadow. O write buffer pode não comitar
        // sem setar nenhum erro — sem readback a falha era silenciosa (o burn de
        // calibração já faz memcmp; o flush adaptativo não). Lê antes de lock.
        const uint32_t* dst = reinterpret_cast<const uint32_t*>(kBank2Base);
        const uint32_t* src = reinterpret_cast<const uint32_t*>(sector_buf);
        const uint32_t nwords = sizeof(sector_buf) / sizeof(uint32_t);
        bool match = true;
        for (uint32_t i = 0u; i < nwords; ++i) {
            if (dst[i] != src[i]) { match = false; break; }
        }
        if (!match) {
            state = FlushState::Idle;
            return fail();   // remarca dirty → retry no próximo ciclo
        }
        flash_lock_bank2();
        state = FlushState::Idle;
        g_sector0_flush_active = false;
        g_last_adaptive_flush_ms = g_nvm_now_ms;
        return !g_ltft_dirty && !g_knock_dirty && !g_ltft_add_dirty && !g_etbcal_dirty;
    }

    return false;
}

// ── EtbCalRecord (última auto-cal ETB) ───────────────────────────────────────
// Shadow RAM + flush SM do setor 0, sem write bloqueante — a auto-cal acontece
// no key-on e o main loop roda tempo de sobra para o flush completar.

bool nvm_save_etb_cal(const EtbCalRecord* rec) noexcept {
    if (rec == nullptr) { return false; }
    EtbCalRecord w = *rec;
    w.magic    = ETB_CAL_RECORD_MAGIC;
    w.version  = ETB_CAL_RECORD_VERSION;
    w.reserved = 0u;
    w.crc32    = 0u;
    w.crc32    = etb_cal_crc32(w);
    g_etbcal_ram = w;
    g_etbcal_dirty = true;
    g_adaptive_flush_asap = true;  // não esperar o rate-limit de 60 s
    return true;
}

bool nvm_load_etb_cal(EtbCalRecord* out) noexcept {
    if (out == nullptr) { return false; }
    if (etb_cal_record_ok(g_etbcal_ram)) {
        *out = g_etbcal_ram;
        return true;
    }
    const uint32_t addr = kBank2Base + kNvmEtbCalOffset;
    std::memcpy(out, reinterpret_cast<const void*>(addr), sizeof(EtbCalRecord));
    if (!etb_cal_record_ok(*out)) { return false; }
    g_etbcal_ram = *out;
    return true;
}

} // namespace ems::hal

#else  // EMS_HOST_TEST ─────────────────────────────────────────────────────

namespace ems::hal {

static int8_t g_ltft[kNvmLtftDim][kNvmLtftDim] = {};
static int8_t g_knock[8][8]      = {};
static int8_t g_ltft_add[kNvmLtftAddDim][kNvmLtftAddDim] = {};
static uint8_t g_cal[11][1024]   = {};  // linha ≥ maior página (lambda 2×kTableCells)
static uint32_t g_erase_cnt   = 0u, g_prog_cnt = 0u;
static bool     g_flash_busy      = false;  // simulates flash BSY timeout when set
static uint32_t g_flash_busy_polls = 0u;     // non-zero → simulate timeout on next op

static NvmBootOpDiag g_boot_op_mock = {};
void nvm_boot_first_op(bool power_on) noexcept {
    g_boot_op_mock = NvmBootOpDiag{};
    if (!power_on) { return; }
    g_boot_op_mock.ran = 1u;
    g_boot_op_mock.first_us = 130u;   // valores fixos do mock: ~120 us de congelamento na 1ª, poucos us na 2ª
    g_boot_op_mock.second_us = 12u;
    g_boot_op_mock.slot = 7u;
}
NvmBootOpDiag nvm_boot_first_op_diag() noexcept { return g_boot_op_mock; }

// EtbCalRecord (última auto-cal ETB)
static EtbCalRecord g_etbcal_mock{};
static bool g_etbcal_mock_valid = false;

bool nvm_save_etb_cal(const EtbCalRecord* rec) noexcept {
    if (rec == nullptr) { return false; }
    EtbCalRecord w = *rec;
    w.magic    = ETB_CAL_RECORD_MAGIC;
    w.version  = ETB_CAL_RECORD_VERSION;
    w.reserved = 0u;
    w.crc32    = 0u;
    w.crc32    = etb_cal_crc32(w);
    g_etbcal_mock = w;
    g_etbcal_mock_valid = true;
    return true;
}

bool nvm_load_etb_cal(EtbCalRecord* out) noexcept {
    if (out == nullptr || !g_etbcal_mock_valid) { return false; }
    if (!etb_cal_record_ok(g_etbcal_mock)) { return false; }
    *out = g_etbcal_mock;
    return true;
}

bool nvm_write_ltft(uint8_t r, uint8_t l, int8_t v) noexcept {
    if (r >= kNvmLtftDim || l >= kNvmLtftDim) { return false; }
    if (g_flash_busy) { return false; }
    g_ltft[r][l] = v; return true;
}
int8_t nvm_read_ltft(uint8_t r, uint8_t l) noexcept {
    if (r >= kNvmLtftDim || l >= kNvmLtftDim) { return 0; }
    return g_ltft[r][l];
}
bool nvm_load_adaptive_maps() noexcept { return true; }
void nvm_set_now_ms(uint32_t) noexcept {}
void nvm_request_adaptive_flush_now() noexcept {}
bool nvm_adaptive_maps_dirty() noexcept { return false; }
bool nvm_adaptive_flush_active() noexcept { return false; }
bool nvm_write_knock(uint8_t r, uint8_t l, int8_t v) noexcept {
    if (r >= 8u || l >= 8u) { return false; }
    if (g_flash_busy) { return false; }
    g_knock[r][l] = v; return true;
}
int8_t nvm_read_knock(uint8_t r, uint8_t l) noexcept {
    if (r >= 8u || l >= 8u) { return 0; }
    return g_knock[r][l];
}
void nvm_reset_knock_map() noexcept { std::memset(g_knock, 0, sizeof(g_knock)); }
bool nvm_write_ltft_add(uint8_t r, uint8_t l, int8_t v) noexcept {
    if (r >= kNvmLtftAddDim || l >= kNvmLtftAddDim) { return false; }
    g_ltft_add[r][l] = v; return true;
}
int8_t nvm_read_ltft_add(uint8_t r, uint8_t l) noexcept {
    if (r >= kNvmLtftAddDim || l >= kNvmLtftAddDim) { return 0; }
    return g_ltft_add[r][l];
}

bool nvm_save_calibration(uint8_t pg, const uint8_t* d, uint16_t l) noexcept {
    if (pg > 10u || d == nullptr || l == 0u) return false;
    if (g_flash_busy) { return false; }
    ++g_erase_cnt; ++g_prog_cnt;
    std::memcpy(g_cal[pg], d, l); return true;
}
bool nvm_load_calibration(uint8_t pg, uint8_t* d, uint16_t l) noexcept {
    if (pg > 10u || d == nullptr || l == 0u) return false;
    std::memcpy(d, g_cal[pg], l); return true;
}
bool nvm_flush_adaptive_maps() noexcept { return true; }

void nvm_test_reset() noexcept {
    std::memset(g_ltft, 0, sizeof(g_ltft));
    std::memset(g_knock, 0, sizeof(g_knock));
    std::memset(g_cal, 0, sizeof(g_cal));
    g_erase_cnt = g_prog_cnt = 0u;
    g_flash_busy = false;
    g_flash_busy_polls = 0u;
    std::memset(&g_etbcal_mock, 0, sizeof(g_etbcal_mock));
    g_etbcal_mock_valid = false;
}
void flash_test_set_busy_polls(uint32_t polls) noexcept {
    g_flash_busy_polls = polls;
    g_flash_busy = (polls > 0u);
}
uint32_t nvm_test_erase_count() noexcept { return g_erase_cnt; }
uint8_t* nvm_host_calibration_image(uint32_t* len) noexcept {
    if (len != nullptr) { *len = static_cast<uint32_t>(sizeof(g_cal)); }
    return &g_cal[0][0];
}
uint32_t nvm_test_program_count() noexcept { return g_prog_cnt; }

} // namespace ems::hal

#endif  // EMS_HOST_TEST
