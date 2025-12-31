/**********************************************************************************************************************
Copyright (c) 2025 Seyond
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For Seyond LiDAR SDK Library
(2-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**********************************************************************************************************************/

#pragma once

#ifdef HAVE_SSE42
#include <nmmintrin.h>
#endif

#include <cstdint>
#include <seyond/common/common_header.hpp>

namespace seyond {

# if !defined(HAVE_SSE42) && !defined(HAVE_ARM_CRC)
static uint64_t crc32c_table[256] = {
    0x00000000, 0xf26b8303, 0xe13b70f7, 0x1350f3f4, 0xc79a971f, 0x35f1141c, 0x26a1e7e8, 0xd4ca64eb, 0x8ad958cf,
    0x78b2dbcc, 0x6be22838, 0x9989ab3b, 0x4d43cfd0, 0xbf284cd3, 0xac78bf27, 0x5e133c24, 0x105ec76f, 0xe235446c,
    0xf165b798, 0x030e349b, 0xd7c45070, 0x25afd373, 0x36ff2087, 0xc494a384, 0x9a879fa0, 0x68ec1ca3, 0x7bbcef57,
    0x89d76c54, 0x5d1d08bf, 0xaf768bbc, 0xbc267848, 0x4e4dfb4b, 0x20bd8ede, 0xd2d60ddd, 0xc186fe29, 0x33ed7d2a,
    0xe72719c1, 0x154c9ac2, 0x061c6936, 0xf477ea35, 0xaa64d611, 0x580f5512, 0x4b5fa6e6, 0xb93425e5, 0x6dfe410e,
    0x9f95c20d, 0x8cc531f9, 0x7eaeb2fa, 0x30e349b1, 0xc288cab2, 0xd1d83946, 0x23b3ba45, 0xf779deae, 0x05125dad,
    0x1642ae59, 0xe4292d5a, 0xba3a117e, 0x4851927d, 0x5b016189, 0xa96ae28a, 0x7da08661, 0x8fcb0562, 0x9c9bf696,
    0x6ef07595, 0x417b1dbc, 0xb3109ebf, 0xa0406d4b, 0x522bee48, 0x86e18aa3, 0x748a09a0, 0x67dafa54, 0x95b17957,
    0xcba24573, 0x39c9c670, 0x2a993584, 0xd8f2b687, 0x0c38d26c, 0xfe53516f, 0xed03a29b, 0x1f682198, 0x5125dad3,
    0xa34e59d0, 0xb01eaa24, 0x42752927, 0x96bf4dcc, 0x64d4cecf, 0x77843d3b, 0x85efbe38, 0xdbfc821c, 0x2997011f,
    0x3ac7f2eb, 0xc8ac71e8, 0x1c661503, 0xee0d9600, 0xfd5d65f4, 0x0f36e6f7, 0x61c69362, 0x93ad1061, 0x80fde395,
    0x72966096, 0xa65c047d, 0x5437877e, 0x4767748a, 0xb50cf789, 0xeb1fcbad, 0x197448ae, 0x0a24bb5a, 0xf84f3859,
    0x2c855cb2, 0xdeeedfb1, 0xcdbe2c45, 0x3fd5af46, 0x7198540d, 0x83f3d70e, 0x90a324fa, 0x62c8a7f9, 0xb602c312,
    0x44694011, 0x5739b3e5, 0xa55230e6, 0xfb410cc2, 0x092a8fc1, 0x1a7a7c35, 0xe811ff36, 0x3cdb9bdd, 0xceb018de,
    0xdde0eb2a, 0x2f8b6829, 0x82f63b78, 0x709db87b, 0x63cd4b8f, 0x91a6c88c, 0x456cac67, 0xb7072f64, 0xa457dc90,
    0x563c5f93, 0x082f63b7, 0xfa44e0b4, 0xe9141340, 0x1b7f9043, 0xcfb5f4a8, 0x3dde77ab, 0x2e8e845f, 0xdce5075c,
    0x92a8fc17, 0x60c37f14, 0x73938ce0, 0x81f80fe3, 0x55326b08, 0xa759e80b, 0xb4091bff, 0x466298fc, 0x1871a4d8,
    0xea1a27db, 0xf94ad42f, 0x0b21572c, 0xdfeb33c7, 0x2d80b0c4, 0x3ed04330, 0xccbbc033, 0xa24bb5a6, 0x502036a5,
    0x4370c551, 0xb11b4652, 0x65d122b9, 0x97baa1ba, 0x84ea524e, 0x7681d14d, 0x2892ed69, 0xdaf96e6a, 0xc9a99d9e,
    0x3bc21e9d, 0xef087a76, 0x1d63f975, 0x0e330a81, 0xfc588982, 0xb21572c9, 0x407ef1ca, 0x532e023e, 0xa145813d,
    0x758fe5d6, 0x87e466d5, 0x94b49521, 0x66df1622, 0x38cc2a06, 0xcaa7a905, 0xd9f75af1, 0x2b9cd9f2, 0xff56bd19,
    0x0d3d3e1a, 0x1e6dcdee, 0xec064eed, 0xc38d26c4, 0x31e6a5c7, 0x22b65633, 0xd0ddd530, 0x0417b1db, 0xf67c32d8,
    0xe52cc12c, 0x1747422f, 0x49547e0b, 0xbb3ffd08, 0xa86f0efc, 0x5a048dff, 0x8ecee914, 0x7ca56a17, 0x6ff599e3,
    0x9d9e1ae0, 0xd3d3e1ab, 0x21b862a8, 0x32e8915c, 0xc083125f, 0x144976b4, 0xe622f5b7, 0xf5720643, 0x07198540,
    0x590ab964, 0xab613a67, 0xb831c993, 0x4a5a4a90, 0x9e902e7b, 0x6cfbad78, 0x7fab5e8c, 0x8dc0dd8f, 0xe330a81a,
    0x115b2b19, 0x020bd8ed, 0xf0605bee, 0x24aa3f05, 0xd6c1bc06, 0xc5914ff2, 0x37faccf1, 0x69e9f0d5, 0x9b8273d6,
    0x88d28022, 0x7ab90321, 0xae7367ca, 0x5c18e4c9, 0x4f48173d, 0xbd23943e, 0xf36e6f75, 0x0105ec76, 0x12551f82,
    0xe03e9c81, 0x34f4f86a, 0xc69f7b69, 0xd5cf889d, 0x27a40b9e, 0x79b737ba, 0x8bdcb4b9, 0x988c474d, 0x6ae7c44e,
    0xbe2da0a5, 0x4c4623a6, 0x5f16d052, 0xad7d5351};
# endif

class CRC {
 public:
  static uint32_t crc32c_calculate(const void* buf, uint64_t size) {
    return crc32c_calculate(0u, buf, size);
  }
#if defined(HAVE_SSE42)
  static uint32_t crc32c_calculate(uint32_t crc, const void *const buf, const size_t size) {
    crc ^= 0xffffffffu;
    const uint8_t *data = reinterpret_cast<const uint8_t *>(buf);
    // Calculate the crc for the data
    for (size_t i = 0; i < (size / sizeof(uint32_t)); ++i) {
      crc = _mm_crc32_u32(crc, *(const uint32_t *)data);
      data += sizeof(uint32_t);
    }
    // Handle remaining bytes: check if there are remaining 16-bit data blocks
    if (size & sizeof(uint16_t)) {
      crc = _mm_crc32_u16(crc, *(const uint16_t *)data);
      data += sizeof(uint16_t);
    }
    // Handle remaining bytes: check if there are remaining 8-bit data blocks
    if (size & sizeof(uint8_t)) {
      crc = _mm_crc32_u8(crc, *(const uint8_t *)data);
    }
    return crc ^ 0xffffffffu;
  }

#elif defined(HAVE_ARM_CRC)
  static uint32_t crc32c_calculate(uint32_t crc, const void *const buf, const size_t buf_len) {
    const uint8_t *p = reinterpret_cast<const uint8_t *>(buf);
    uint32_t l = crc ^ 0xffffffffu;
    size_t len = buf_len;
#define CRC32X(crc, value) __asm__("crc32x %w[c], %w[c], %x[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define CRC32W(crc, value) __asm__("crc32w %w[c], %w[c], %w[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define CRC32H(crc, value) __asm__("crc32h %w[c], %w[c], %w[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define CRC32B(crc, value) __asm__("crc32b %w[c], %w[c], %w[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define CRC32CX(crc, value) __asm__("crc32cx %w[c], %w[c], %x[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define CRC32CW(crc, value) __asm__("crc32cw %w[c], %w[c], %w[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define CRC32CH(crc, value) __asm__("crc32ch %w[c], %w[c], %w[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define CRC32CB(crc, value) __asm__("crc32cb %w[c], %w[c], %w[v]":[c]"+r"(crc):[v]"r"(value))  // NOLINT
#define STEP1 do {                                              \
    CRC32CB(l, *p++);                                           \
    len--;                                                      \
} while (0)

#define STEP2 do {                                              \
    CRC32CH(l, *(uint16_t *)p);                                 \
    p += 2;                                                     \
    len -= 2;                                                   \
} while (0)

#define STEP4 do {                                              \
    CRC32CW(l, *(uint32_t *)p);                                 \
    p += 4;                                                     \
    len -= 4;                                                   \
} while (0)

#define STEP8 do {                                              \
    CRC32CX(l, *(uint64_t *)p);                                 \
    p += 8;                                                     \
    len -= 8;                                                   \
} while (0)

    // 512 way loop inline expansion
    while (len >= 512) {
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
    }
    // Use if to judge directly, the effect will be higher
    if (len >= 256) {
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
    }

    if (len >= 128) {
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
    }

    if (len >= 64) {
      STEP8; STEP8; STEP8; STEP8;
      STEP8; STEP8; STEP8; STEP8;
    }

    if (len >= 32) {
      STEP8; STEP8; STEP8; STEP8;
    }

    if (len >= 16) {
      STEP8; STEP8;
    }

    if (len >= 8) {
      STEP8;
    }

    if (len >= 4) {
      STEP4;
    }

    if (len >= 2) {
      STEP2;
    }

    if (len >= 1) {
      STEP1;
    }
#undef STEP8
#undef STEP4
#undef STEP2
#undef STEP1
    return l ^ 0xffffffffu;
  }
#else
  static uint32_t crc32c_calculate(uint32_t crc, const void *const buf, uint64_t size) {
    crc ^= 0xffffffffu;
    const uint8_t* data = reinterpret_cast<const uint8_t*>(buf);
    while (size >= 4) {
      crc ^= (uint32_t)(*data++) & 0xFFU;
      crc ^= ((uint32_t)(*data++) & 0xFFU) << 8;
      crc ^= ((uint32_t)(*data++) & 0xFFU) << 16;
      crc ^= ((uint32_t)(*data++) & 0xFFU) << 24;

      crc = crc32c_table[crc & 0xFFU] ^ (crc >> 8);
      crc = crc32c_table[crc & 0xFFU] ^ (crc >> 8);
      crc = crc32c_table[crc & 0xFFU] ^ (crc >> 8);
      crc = crc32c_table[crc & 0xFFU] ^ (crc >> 8);
      size -= 4;
    }

    while (size != 0) {
      size--;
      crc = crc32c_table[(crc ^ (uint32_t)(*data++)) & 0xFFU] ^ (crc >> 8);
    }
    return crc ^ 0xffffffffu;
  }
#endif

  static bool crc32c_check_header(const InnoCommonHeader* header) {
    if (header == nullptr) {
      return false;
    }
    uint32_t crc = CRC::crc32c_calculate(&header->version, sizeof(header->version));
    size_t off = offsetof(InnoCommonHeader, size);
    crc = CRC::crc32c_calculate(crc, &header->size, header->size - off);
    if (crc != header->checksum) {
      SY_LOG_DEBUG("CRC error %u, expected %u", crc, header->checksum);
      return false;
    }
    return true;
  }

  static void update_crc32c_header(InnoCommonHeader* header) {
    if (header == nullptr) {
      return;
    }
    uint32_t crc = CRC::crc32c_calculate(&header->version, sizeof(header->version));
    size_t off = offsetof(InnoCommonHeader, size);
    crc = CRC::crc32c_calculate(crc, &header->size, header->size - off);
    header->checksum = crc;
  }
};
}  // namespace seyond
