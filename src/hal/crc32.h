#pragma once

#include <cstdint>

namespace ems::hal {

// CRC-32 ISO-HDLC (zlib/Ethernet): polinómio refletido 0xEDB88320,
// init 0xFFFFFFFF, XOR final. Usado pelo RuntimeSyncSeed (flash.cpp) e pelo
// envelope do protocolo TunerStudio (ui_protocol.cpp) — ambos exigem
// exatamente esta variante.
inline uint32_t crc32_update(uint32_t crc, uint8_t data) noexcept {
    crc ^= data;
    for (uint8_t i = 0u; i < 8u; ++i) {
        const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
        crc = (crc >> 1u) ^ (0xEDB88320u & mask);
    }
    return crc;
}

// COM-4: tabela gerada em compile-time (mesmo polinómio/init/xor — bit-exata com a
// variante bitwise). O envelope de 807 B pagava ~6,5k iterações de bit por CRC; a
// tabela faz 1 lookup/byte (~8× mais rápido), libertando margem no slot de 2 ms.
struct Crc32Table {
    uint32_t t[256];
    constexpr Crc32Table() : t{} {
        for (uint32_t i = 0u; i < 256u; ++i) {
            uint32_t c = i;
            for (uint8_t k = 0u; k < 8u; ++k) {
                const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(c & 1u)));
                c = (c >> 1u) ^ (0xEDB88320u & mask);
            }
            t[i] = c;
        }
    }
};
inline constexpr Crc32Table kCrc32Table{};

inline uint32_t crc32_calc(const uint8_t* data, uint32_t len) noexcept {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < len; ++i) {
        crc = (crc >> 8u) ^ kCrc32Table.t[(crc ^ data[i]) & 0xFFu];
    }
    return ~crc;
}

}  // namespace ems::hal
