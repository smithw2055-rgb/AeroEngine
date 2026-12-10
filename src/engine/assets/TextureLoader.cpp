#include "aero_engine/assets/TextureLoader.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>

namespace aero_engine {

namespace {

constexpr std::uint32_t kMaxImageDim = 16384u;

[[nodiscard]] inline std::uint16_t ReadLe16(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8u));
}

[[nodiscard]] inline std::uint32_t ReadLe32(const std::uint8_t* p) noexcept {
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8u) |
           (static_cast<std::uint32_t>(p[2]) << 16u) |
           (static_cast<std::uint32_t>(p[3]) << 24u);
}

[[nodiscard]] inline std::int32_t ReadLeS32(const std::uint8_t* p) noexcept {
    const std::uint32_t u = ReadLe32(p);
    std::int32_t s = 0;
    std::memcpy(&s, &u, sizeof(s));
    return s;
}

[[nodiscard]] inline std::uint32_t ReadBe32(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint32_t>(p[0]) << 24u) |
           (static_cast<std::uint32_t>(p[1]) << 16u) |
           (static_cast<std::uint32_t>(p[2]) << 8u) |
           static_cast<std::uint32_t>(p[3]);
}

inline void AppendBe32(std::vector<std::uint8_t>& out, std::uint32_t v) {
    out.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
    out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
}

[[nodiscard]] std::uint32_t ComputeCrc32(const std::uint8_t* data, std::size_t len) noexcept {
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const std::uint32_t mask = (crc & 1u) ? 0xEDB88320u : 0u;
            crc = (crc >> 1u) ^ mask;
        }
    }
    return ~crc;
}

[[nodiscard]] std::uint32_t ComputeAdler32(const std::uint8_t* data, std::size_t len) noexcept {
    std::uint32_t a = 1u;
    std::uint32_t b = 0u;
    for (std::size_t i = 0; i < len; ++i) {
        a = (a + data[i]) % 65521u;
        b = (b + a) % 65521u;
    }
    return (b << 16u) | a;
}

// ============================================================================
// RFC 1951 DEFLATE / Zlib Decompressor (zero external dependencies)
// ============================================================================
struct BitReader {
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    std::size_t bytePos = 0;
    std::uint64_t bitBuf = 0;
    int bitCount = 0;

    void Refill() noexcept {
        if (bitCount <= 32 && bytePos + 4u <= size) {
            const std::uint64_t b0 = data[bytePos];
            const std::uint64_t b1 = data[bytePos + 1u];
            const std::uint64_t b2 = data[bytePos + 2u];
            const std::uint64_t b3 = data[bytePos + 3u];
            bitBuf |= (b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)) << bitCount;
            bytePos += 4u;
            bitCount += 32;
        }
        while (bitCount <= 56 && bytePos < size) {
            bitBuf |= static_cast<std::uint64_t>(data[bytePos++]) << bitCount;
            bitCount += 8;
        }
    }

    [[nodiscard]] bool ReadBits(int count, std::uint32_t& out) noexcept {
        if (bitCount < count) {
            Refill();
            if (bitCount < count) return false;
        }
        out = static_cast<std::uint32_t>(
            bitBuf & ((count == 32) ? 0xFFFFFFFFull : ((1ull << count) - 1ull)));
        bitBuf >>= count;
        bitCount -= count;
        return true;
    }

    void AlignToByte() noexcept {
        const int discard = bitCount & 7;
        bitBuf >>= discard;
        bitCount -= discard;
    }

    [[nodiscard]] bool ReadAlignedByte(std::uint8_t& out) noexcept {
        if (bitCount >= 8) {
            out = static_cast<std::uint8_t>(bitBuf & 0xFFu);
            bitBuf >>= 8;
            bitCount -= 8;
            return true;
        }
        if (bytePos >= size) return false;
        out = data[bytePos++];
        return true;
    }
};

struct HuffmanTree {
    static constexpr int kMaxBits = 15;
    static constexpr int kFastBits = 9;
    static constexpr std::uint32_t kFastMask = (1u << kFastBits) - 1u;
    std::array<int, kMaxBits + 1> count{};
    std::array<int, kMaxBits + 1> firstCode{};
    std::array<int, kMaxBits + 1> firstSymbol{};
    std::vector<std::uint16_t> symbols;
    std::array<std::uint32_t, 1u << kFastBits> fastTable{};

    bool Build(const std::uint8_t* lengths, std::size_t numSymbols) {
        count.fill(0);
        fastTable.fill(0u);
        for (std::size_t i = 0; i < numSymbols; ++i) {
            if (lengths[i] > kMaxBits) return false;
            if (lengths[i] > 0u) ++count[lengths[i]];
        }

        int code = 0;
        int idx = 0;
        for (int bits = 1; bits <= kMaxBits; ++bits) {
            code = (code + count[bits - 1]) << 1;
            firstCode[bits] = code;
            firstSymbol[bits] = idx;
            idx += count[bits];
        }

        symbols.assign(static_cast<std::size_t>(idx), 0u);
        std::array<int, kMaxBits + 1> offsets = firstSymbol;
        for (std::size_t i = 0; i < numSymbols; ++i) {
            const std::uint8_t len = lengths[i];
            if (len > 0u) {
                symbols[static_cast<std::size_t>(offsets[len]++)] = static_cast<std::uint16_t>(i);
            }
        }

        for (int bits = 1; bits <= kFastBits; ++bits) {
            const int cnt = count[bits];
            if (cnt <= 0) continue;
            int c = firstCode[bits];
            const int baseIdx = firstSymbol[bits];
            const std::uint32_t step = 1u << bits;
            for (int j = 0; j < cnt; ++j, ++c) {
                std::uint32_t rev = 0u;
                for (int b = 0; b < bits; ++b) {
                    if (((c >> (bits - 1 - b)) & 1) != 0) {
                        rev |= (1u << b);
                    }
                }
                const std::uint32_t entry =
                    (static_cast<std::uint32_t>(bits) << 16u) |
                    static_cast<std::uint32_t>(symbols[static_cast<std::size_t>(baseIdx + j)]);
                for (std::uint32_t k = rev; k < (1u << kFastBits); k += step) {
                    fastTable[k] = entry;
                }
            }
        }
        return true;
    }

    [[nodiscard]] bool Decode(BitReader& br, std::uint16_t& outSym) const noexcept {
        if (br.bitCount < kFastBits) {
            br.Refill();
        }
        if (br.bitCount > 0) {
            const std::uint32_t entry = fastTable[br.bitBuf & kFastMask];
            if (entry != 0u) {
                const int len = static_cast<int>(entry >> 16u);
                if (len <= br.bitCount) {
                    outSym = static_cast<std::uint16_t>(entry & 0xFFFFu);
                    br.bitBuf >>= len;
                    br.bitCount -= len;
                    return true;
                }
            }
        }

        int code = 0;
        for (int bits = 1; bits <= kMaxBits; ++bits) {
            std::uint32_t bit = 0;
            if (!br.ReadBits(1, bit)) return false;
            code = (code << 1) | static_cast<int>(bit);
            const int diff = code - firstCode[bits];
            if (diff >= 0 && diff < count[bits]) {
                outSym = symbols[static_cast<std::size_t>(firstSymbol[bits] + diff)];
                return true;
            }
        }
        return false;
    }
};

bool InflateZlib(
    const std::uint8_t* src,
    std::size_t srcSize,
    std::vector<std::uint8_t>& out,
    std::size_t expectedOutBytes = 0u) {
    if (!src || srcSize < 6u) return false;
    const std::uint8_t cmf = src[0];
    const std::uint8_t flg = src[1];
    if ((cmf & 0x0Fu) != 8u) return false;
    if (((static_cast<std::uint32_t>(cmf) << 8u) | flg) % 31u != 0u) return false;
    if ((flg & 0x20u) != 0u) return false; // Preset dictionary not supported in PNG

    BitReader br{src + 2u, srcSize - 2u, 0, 0, 0};
    out.clear();
    if (expectedOutBytes > 0u) {
        out.reserve(expectedOutBytes);
    }

    static constexpr int kLenBase[29] = {
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
        35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static constexpr int kLenExtra[29] = {
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
        3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static constexpr int kDistBase[30] = {
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
        257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    static constexpr int kDistExtra[30] = {
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
        7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
    static constexpr std::size_t kCodeLenOrder[19] = {
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};

    bool finalBlock = false;
    while (!finalBlock) {
        std::uint32_t bFinal = 0, bType = 0;
        if (!br.ReadBits(1, bFinal) || !br.ReadBits(2, bType)) return false;
        finalBlock = (bFinal != 0u);

        if (bType == 0u) {
            br.AlignToByte();
            std::uint8_t b[4]{};
            for (int i = 0; i < 4; ++i) {
                if (!br.ReadAlignedByte(b[i])) return false;
            }
            const std::uint16_t len = ReadLe16(b);
            const std::uint16_t nlen = ReadLe16(b + 2);
            if (static_cast<std::uint16_t>(~len) != nlen) return false;
            const std::size_t needOut = out.size() + len;
            if (needOut > out.capacity()) {
                out.reserve(std::max(out.capacity() * 2u, needOut));
            }
            for (std::uint16_t i = 0; i < len; ++i) {
                std::uint8_t byteVal = 0;
                if (!br.ReadAlignedByte(byteVal)) return false;
                out.push_back(byteVal);
            }
        } else if (bType == 1u || bType == 2u) {
            HuffmanTree litLenTree;
            HuffmanTree distTree;
            if (bType == 1u) {
                std::array<std::uint8_t, 288> litLens{};
                for (std::size_t i = 0; i <= 143; ++i) litLens[i] = 8u;
                for (std::size_t i = 144; i <= 255; ++i) litLens[i] = 9u;
                for (std::size_t i = 256; i <= 279; ++i) litLens[i] = 7u;
                for (std::size_t i = 280; i <= 287; ++i) litLens[i] = 8u;
                std::array<std::uint8_t, 32> distLens{};
                distLens.fill(5u);
                if (!litLenTree.Build(litLens.data(), litLens.size()) ||
                    !distTree.Build(distLens.data(), distLens.size())) {
                    return false;
                }
            } else {
                std::uint32_t hlit = 0, hdist = 0, hclen = 0;
                if (!br.ReadBits(5, hlit) || !br.ReadBits(5, hdist) || !br.ReadBits(4, hclen)) return false;
                const std::size_t numLit = static_cast<std::size_t>(hlit) + 257u;
                const std::size_t numDist = static_cast<std::size_t>(hdist) + 1u;
                const std::size_t numCodeLen = static_cast<std::size_t>(hclen) + 4u;
                if (numLit > 286u || numDist > 30u || numCodeLen > 19u) return false;

                std::array<std::uint8_t, 19> clLens{};
                for (std::size_t i = 0; i < numCodeLen; ++i) {
                    std::uint32_t v = 0;
                    if (!br.ReadBits(3, v)) return false;
                    clLens[kCodeLenOrder[i]] = static_cast<std::uint8_t>(v);
                }
                HuffmanTree clTree;
                if (!clTree.Build(clLens.data(), clLens.size())) return false;

                std::vector<std::uint8_t> allLens(numLit + numDist, 0u);
                std::size_t idx = 0;
                while (idx < allLens.size()) {
                    std::uint16_t sym = 0;
                    if (!clTree.Decode(br, sym)) return false;
                    if (sym < 16u) {
                        allLens[idx++] = static_cast<std::uint8_t>(sym);
                    } else if (sym == 16u) {
                        if (idx == 0u) return false;
                        std::uint32_t rep = 0;
                        if (!br.ReadBits(2, rep)) return false;
                        const std::size_t count = static_cast<std::size_t>(rep) + 3u;
                        const std::uint8_t prev = allLens[idx - 1u];
                        if (idx + count > allLens.size()) return false;
                        for (std::size_t r = 0; r < count; ++r) allLens[idx++] = prev;
                    } else if (sym == 17u) {
                        std::uint32_t rep = 0;
                        if (!br.ReadBits(3, rep)) return false;
                        const std::size_t count = static_cast<std::size_t>(rep) + 3u;
                        if (idx + count > allLens.size()) return false;
                        idx += count;
                    } else if (sym == 18u) {
                        std::uint32_t rep = 0;
                        if (!br.ReadBits(7, rep)) return false;
                        const std::size_t count = static_cast<std::size_t>(rep) + 11u;
                        if (idx + count > allLens.size()) return false;
                        idx += count;
                    } else {
                        return false;
                    }
                }
                if (!litLenTree.Build(allLens.data(), numLit) ||
                    !distTree.Build(allLens.data() + numLit, numDist)) {
                    return false;
                }
            }

            while (true) {
                std::uint16_t sym = 0;
                if (!litLenTree.Decode(br, sym)) return false;
                if (sym < 256u) {
                    out.push_back(static_cast<std::uint8_t>(sym));
                } else if (sym == 256u) {
                    break;
                } else if (sym <= 285u) {
                    const std::size_t lIdx = static_cast<std::size_t>(sym - 257u);
                    std::uint32_t extra = 0;
                    if (kLenExtra[lIdx] > 0 && !br.ReadBits(kLenExtra[lIdx], extra)) return false;
                    const std::size_t matchLen = static_cast<std::size_t>(kLenBase[lIdx]) + static_cast<std::size_t>(extra);

                    std::uint16_t distSym = 0;
                    if (!distTree.Decode(br, distSym) || distSym >= 30u) return false;
                    std::uint32_t distExtra = 0;
                    if (kDistExtra[distSym] > 0 && !br.ReadBits(kDistExtra[distSym], distExtra)) return false;
                    const std::size_t dist = static_cast<std::size_t>(kDistBase[distSym]) + static_cast<std::size_t>(distExtra);
                    if (dist == 0u || dist > out.size()) return false;

                    const std::size_t prevSize = out.size();
                    const std::size_t newSize = prevSize + matchLen;
                    if (newSize > out.capacity()) {
                        out.reserve(std::max(out.capacity() * 2u, newSize));
                    }
                    out.resize(newSize);
                    std::uint8_t* dst = out.data() + prevSize;
                    const std::uint8_t* matchSrc = dst - dist;
                    if (dist >= matchLen) {
                        std::memcpy(dst, matchSrc, matchLen);
                    } else if (dist == 1u) {
                        std::memset(dst, matchSrc[0], matchLen);
                    } else {
                        for (std::size_t k = 0; k < matchLen; ++k) {
                            dst[k] = dst[k - dist];
                        }
                    }
                } else {
                    return false;
                }
            }
        } else {
            return false;
        }
    }
    return true;
}

[[nodiscard]] inline std::uint8_t PaethPredictor(int a, int b, int c) noexcept {
    const int p = a + b - c;
    const int pa = std::abs(p - a);
    const int pb = std::abs(p - b);
    const int pc = std::abs(p - c);
    if (pa <= pb && pa <= pc) return static_cast<std::uint8_t>(a);
    if (pb <= pc) return static_cast<std::uint8_t>(b);
    return static_cast<std::uint8_t>(c);
}

bool DecodePng(const std::uint8_t* bytes, std::size_t size, TextureImageData& out, std::string* outError) {
    static constexpr std::uint8_t kSig[8] = {0x89u, 'P', 'N', 'G', 0x0Du, 0x0Au, 0x1Au, 0x0Au};
    if (size < 33u || std::memcmp(bytes, kSig, 8u) != 0) return false;

    std::uint32_t width = 0, height = 0;
    std::uint8_t bitDepth = 0, colorType = 0, interlace = 0;
    bool hasIhdr = false;
    std::vector<std::uint8_t> palette;
    std::vector<std::uint8_t> trns;
    std::vector<std::uint8_t> idat;
    idat.reserve(size);

    std::size_t off = 8u;
    while (off + 12u <= size) {
        const std::uint32_t chunkLen = ReadBe32(bytes + off);
        const char* cType = reinterpret_cast<const char*>(bytes + off + 4u);
        off += 8u;
        if (off + static_cast<std::size_t>(chunkLen) + 4u > size) {
            if (outError) *outError = "Truncated PNG chunk";
            return false;
        }
        const std::uint8_t* chunkData = bytes + off;
        off += static_cast<std::size_t>(chunkLen) + 4u; // skip payload + CRC

        if (std::memcmp(cType, "IHDR", 4u) == 0) {
            if (chunkLen < 13u) return false;
            width = ReadBe32(chunkData);
            height = ReadBe32(chunkData + 4u);
            bitDepth = chunkData[8];
            colorType = chunkData[9];
            const std::uint8_t comp = chunkData[10];
            const std::uint8_t filt = chunkData[11];
            interlace = chunkData[12];
            if (width == 0u || height == 0u || width > kMaxImageDim || height > kMaxImageDim ||
                comp != 0u || filt != 0u || interlace != 0u || bitDepth != 8u) {
                if (outError) *outError = "Unsupported PNG format (expected non-interlaced 8-bit)";
                return false;
            }
            hasIhdr = true;
        } else if (std::memcmp(cType, "PLTE", 4u) == 0) {
            palette.assign(chunkData, chunkData + chunkLen);
        } else if (std::memcmp(cType, "tRNS", 4u) == 0) {
            trns.assign(chunkData, chunkData + chunkLen);
        } else if (std::memcmp(cType, "IDAT", 4u) == 0) {
            idat.insert(idat.end(), chunkData, chunkData + chunkLen);
        } else if (std::memcmp(cType, "IEND", 4u) == 0) {
            break;
        }
    }

    if (!hasIhdr || idat.empty()) {
        if (outError) *outError = "PNG missing IHDR or IDAT";
        return false;
    }

    std::size_t bpp = 0;
    if (colorType == 0u || colorType == 3u) bpp = 1u;
    else if (colorType == 2u) bpp = 3u;
    else if (colorType == 4u) bpp = 2u;
    else if (colorType == 6u) bpp = 4u;
    else {
        if (outError) *outError = "Unsupported PNG color type";
        return false;
    }

    const std::size_t stride = static_cast<std::size_t>(width) * bpp;
    const std::size_t expectedRawSize = static_cast<std::size_t>(height) * (stride + 1u);
    std::vector<std::uint8_t> raw;
    if (!InflateZlib(idat.data(), idat.size(), raw, expectedRawSize)) {
        if (outError) *outError = "Failed to inflate PNG IDAT zlib stream";
        return false;
    }

    if (raw.size() < expectedRawSize) {
        if (outError) *outError = "Inflated PNG scanlines shorter than expected";
        return false;
    }

    std::vector<std::uint8_t> recon(static_cast<std::size_t>(height) * stride, 0u);
    for (std::uint32_t y = 0; y < height; ++y) {
        const std::uint8_t* srcRow = raw.data() + static_cast<std::size_t>(y) * (stride + 1u);
        const std::uint8_t filter = srcRow[0];
        const std::uint8_t* rowIn = srcRow + 1u;
        std::uint8_t* rowOut = recon.data() + static_cast<std::size_t>(y) * stride;
        const std::uint8_t* prevRow = (y > 0u) ? (recon.data() + static_cast<std::size_t>(y - 1u) * stride) : nullptr;

        if (filter == 0u) {
            std::memcpy(rowOut, rowIn, stride);
            continue;
        }
        if (filter > 4u) {
            if (outError) *outError = "Invalid PNG scanline filter";
            return false;
        }
        for (std::size_t x = 0; x < stride; ++x) {
            const int left = (x >= bpp) ? static_cast<int>(rowOut[x - bpp]) : 0;
            const int up = prevRow ? static_cast<int>(prevRow[x]) : 0;
            const int upLeft = (prevRow && x >= bpp) ? static_cast<int>(prevRow[x - bpp]) : 0;
            int val = static_cast<int>(rowIn[x]);
            switch (filter) {
                case 1u: val = (val + left) & 0xFF; break;
                case 2u: val = (val + up) & 0xFF; break;
                case 3u: val = (val + ((left + up) >> 1)) & 0xFF; break;
                case 4u: val = (val + static_cast<int>(PaethPredictor(left, up, upLeft))) & 0xFF; break;
                default: break;
            }
            rowOut[x] = static_cast<std::uint8_t>(val);
        }
    }

    out.width = width;
    out.height = height;
    if (colorType == 6u) {
        out.rgba = std::move(recon);
        return true;
    }
    out.rgba.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u);

    for (std::uint32_t y = 0; y < height; ++y) {
        const std::uint8_t* srcRow = recon.data() + static_cast<std::size_t>(y) * stride;
        std::uint8_t* dstRow = out.rgba.data() + static_cast<std::size_t>(y) * width * 4u;
        for (std::uint32_t x = 0; x < width; ++x) {
            std::uint8_t r = 255u, g = 255u, b = 255u, a = 255u;
            if (colorType == 6u) {
                r = srcRow[x * 4u + 0u];
                g = srcRow[x * 4u + 1u];
                b = srcRow[x * 4u + 2u];
                a = srcRow[x * 4u + 3u];
            } else if (colorType == 2u) {
                r = srcRow[x * 3u + 0u];
                g = srcRow[x * 3u + 1u];
                b = srcRow[x * 3u + 2u];
            } else if (colorType == 4u) {
                r = g = b = srcRow[x * 2u + 0u];
                a = srcRow[x * 2u + 1u];
            } else if (colorType == 0u) {
                r = g = b = srcRow[x];
            } else if (colorType == 3u) {
                const std::size_t pIdx = static_cast<std::size_t>(srcRow[x]);
                if (pIdx * 3u + 2u < palette.size()) {
                    r = palette[pIdx * 3u + 0u];
                    g = palette[pIdx * 3u + 1u];
                    b = palette[pIdx * 3u + 2u];
                }
                if (pIdx < trns.size()) {
                    a = trns[pIdx];
                }
            }
            dstRow[x * 4u + 0u] = r;
            dstRow[x * 4u + 1u] = g;
            dstRow[x * 4u + 2u] = b;
            dstRow[x * 4u + 3u] = a;
        }
    }
    return true;
}

bool DecodeBmp(const std::uint8_t* bytes, std::size_t size, TextureImageData& out, std::string* outError) {
    if (size < 54u || bytes[0] != 'B' || bytes[1] != 'M') return false;
    const std::uint32_t pixelOffset = ReadLe32(bytes + 10u);
    const std::uint32_t dibSize = ReadLe32(bytes + 14u);
    if (dibSize < 40u || pixelOffset >= size) {
        if (outError) *outError = "Invalid BMP header";
        return false;
    }
    const std::int32_t rawW = ReadLeS32(bytes + 18u);
    const std::int32_t rawH = ReadLeS32(bytes + 22u);
    const std::uint16_t bpp = ReadLe16(bytes + 28u);
    const std::uint32_t compression = ReadLe32(bytes + 30u);

    if (rawW <= 0 || rawH == 0 || (bpp != 24u && bpp != 32u) || (compression != 0u && compression != 3u)) {
        if (outError) *outError = "Unsupported BMP format (expected 24/32-bit uncompressed)";
        return false;
    }
    const bool topDown = rawH < 0;
    const std::uint32_t width = static_cast<std::uint32_t>(rawW);
    const std::uint32_t height = static_cast<std::uint32_t>(topDown ? -rawH : rawH);
    if (width > kMaxImageDim || height > kMaxImageDim) return false;

    const std::size_t bytesPerPixel = bpp / 8u;
    const std::size_t rowStride = ((static_cast<std::size_t>(width) * bytesPerPixel) + 3u) & ~std::size_t(3u);
    if (static_cast<std::size_t>(pixelOffset) + rowStride * static_cast<std::size_t>(height) > size) {
        if (outError) *outError = "Truncated BMP pixel payload";
        return false;
    }

    out.width = width;
    out.height = height;
    out.rgba.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u);

    for (std::uint32_t y = 0; y < height; ++y) {
        const std::uint32_t srcY = topDown ? y : (height - 1u - y);
        const std::uint8_t* srcRow = bytes + pixelOffset + static_cast<std::size_t>(srcY) * rowStride;
        std::uint8_t* dstRow = out.rgba.data() + static_cast<std::size_t>(y) * width * 4u;
        for (std::uint32_t x = 0; x < width; ++x) {
            const std::uint8_t* px = srcRow + static_cast<std::size_t>(x) * bytesPerPixel;
            dstRow[x * 4u + 0u] = px[2];
            dstRow[x * 4u + 1u] = px[1];
            dstRow[x * 4u + 2u] = px[0];
            dstRow[x * 4u + 3u] = (bytesPerPixel == 4u) ? px[3] : 255u;
        }
    }
    return true;
}

bool DecodePpm(const std::uint8_t* bytes, std::size_t size, TextureImageData& out, std::string* outError) {
    if (size < 7u || bytes[0] != 'P') return false;
    const char fmt = static_cast<char>(bytes[1]);
    if (fmt != '6' && fmt != '3' && fmt != '5') return false;

    std::size_t pos = 2u;
    auto skipWsAndComments = [&]() {
        while (pos < size) {
            const char c = static_cast<char>(bytes[pos]);
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos;
            } else if (c == '#') {
                while (pos < size && bytes[pos] != '\n') ++pos;
            } else {
                break;
            }
        }
    };
    auto readUint = [&](std::uint32_t& v) -> bool {
        skipWsAndComments();
        if (pos >= size || bytes[pos] < '0' || bytes[pos] > '9') return false;
        std::uint32_t acc = 0;
        while (pos < size && bytes[pos] >= '0' && bytes[pos] <= '9') {
            acc = acc * 10u + static_cast<std::uint32_t>(bytes[pos++] - '0');
        }
        v = acc;
        return true;
    };

    std::uint32_t width = 0, height = 0, maxVal = 0;
    if (!readUint(width) || !readUint(height) || !readUint(maxVal)) {
        if (outError) *outError = "Malformed PPM/PGM header";
        return false;
    }
    if (width == 0u || height == 0u || width > kMaxImageDim || height > kMaxImageDim || maxVal == 0u || maxVal > 255u) {
        if (outError) *outError = "Unsupported PPM/PGM dimensions or maxVal";
        return false;
    }
    if (pos < size && (bytes[pos] == ' ' || bytes[pos] == '\t' || bytes[pos] == '\r' || bytes[pos] == '\n')) {
        ++pos;
    }

    const std::size_t pixelCount = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    out.width = width;
    out.height = height;
    out.rgba.resize(pixelCount * 4u);

    auto scaleByte = [maxVal](std::uint32_t v) -> std::uint8_t {
        return static_cast<std::uint8_t>(std::min<std::uint32_t>(255u, (v * 255u) / maxVal));
    };

    if (fmt == '6') {
        if (pos + pixelCount * 3u > size) {
            if (outError) *outError = "Truncated P6 PPM data";
            return false;
        }
        for (std::size_t i = 0; i < pixelCount; ++i) {
            out.rgba[i * 4u + 0u] = scaleByte(bytes[pos + i * 3u + 0u]);
            out.rgba[i * 4u + 1u] = scaleByte(bytes[pos + i * 3u + 1u]);
            out.rgba[i * 4u + 2u] = scaleByte(bytes[pos + i * 3u + 2u]);
            out.rgba[i * 4u + 3u] = 255u;
        }
        return true;
    }
    if (fmt == '5') {
        if (pos + pixelCount > size) {
            if (outError) *outError = "Truncated P5 PGM data";
            return false;
        }
        for (std::size_t i = 0; i < pixelCount; ++i) {
            const std::uint8_t g = scaleByte(bytes[pos + i]);
            out.rgba[i * 4u + 0u] = g;
            out.rgba[i * 4u + 1u] = g;
            out.rgba[i * 4u + 2u] = g;
            out.rgba[i * 4u + 3u] = 255u;
        }
        return true;
    }
    // P3 ASCII
    for (std::size_t i = 0; i < pixelCount; ++i) {
        std::uint32_t r = 0, g = 0, b = 0;
        if (!readUint(r) || !readUint(g) || !readUint(b)) {
            if (outError) *outError = "Truncated P3 PPM data";
            return false;
        }
        out.rgba[i * 4u + 0u] = scaleByte(r);
        out.rgba[i * 4u + 1u] = scaleByte(g);
        out.rgba[i * 4u + 2u] = scaleByte(b);
        out.rgba[i * 4u + 3u] = 255u;
    }
    return true;
}

bool DecodeTga(const std::uint8_t* bytes, std::size_t size, TextureImageData& out, std::string* outError) {
    if (size < 18u) return false;
    const std::uint8_t idLen = bytes[0];
    const std::uint8_t colorMapType = bytes[1];
    const std::uint8_t imageType = bytes[2];
    const std::uint16_t width = ReadLe16(bytes + 12u);
    const std::uint16_t height = ReadLe16(bytes + 14u);
    const std::uint8_t bpp = bytes[16];
    const std::uint8_t desc = bytes[17];

    if (colorMapType != 0u || width == 0u || height == 0u || width > kMaxImageDim || height > kMaxImageDim) {
        return false;
    }
    const bool validType = (imageType == 2u || imageType == 10u || imageType == 3u);
    if (!validType) return false;
    if ((imageType == 2u || imageType == 10u) && (bpp != 24u && bpp != 32u)) return false;
    if (imageType == 3u && bpp != 8u) return false;

    const std::size_t bytesPerPx = bpp / 8u;
    std::size_t pos = 18u + static_cast<std::size_t>(idLen);
    if (pos >= size) return false;

    const std::size_t pixelCount = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    std::vector<std::uint8_t> rawRgba(pixelCount * 4u, 255u);

    auto readPixel = [&](std::size_t dstPxIdx) -> bool {
        if (pos + bytesPerPx > size) return false;
        std::uint8_t* dst = rawRgba.data() + dstPxIdx * 4u;
        if (bytesPerPx == 1u) {
            dst[0] = dst[1] = dst[2] = bytes[pos];
            dst[3] = 255u;
        } else {
            dst[0] = bytes[pos + 2u];
            dst[1] = bytes[pos + 1u];
            dst[2] = bytes[pos + 0u];
            dst[3] = (bytesPerPx == 4u) ? bytes[pos + 3u] : 255u;
        }
        pos += bytesPerPx;
        return true;
    };

    if (imageType == 2u || imageType == 3u) {
        for (std::size_t i = 0; i < pixelCount; ++i) {
            if (!readPixel(i)) {
                if (outError) *outError = "Truncated TGA pixel data";
                return false;
            }
        }
    } else {
        std::size_t i = 0;
        while (i < pixelCount) {
            if (pos >= size) {
                if (outError) *outError = "Truncated RLE TGA data";
                return false;
            }
            const std::uint8_t hdr = bytes[pos++];
            const std::size_t count = static_cast<std::size_t>(hdr & 0x7Fu) + 1u;
            if (i + count > pixelCount) {
                if (outError) *outError = "TGA RLE packet overflow";
                return false;
            }
            if ((hdr & 0x80u) != 0u) {
                if (!readPixel(i)) return false;
                const std::uint8_t* rep = rawRgba.data() + i * 4u;
                for (std::size_t k = 1u; k < count; ++k) {
                    std::memcpy(rawRgba.data() + (i + k) * 4u, rep, 4u);
                }
                i += count;
            } else {
                for (std::size_t k = 0; k < count; ++k) {
                    if (!readPixel(i++)) return false;
                }
            }
        }
    }

    const bool topOrigin = (desc & 0x20u) != 0u;
    out.width = width;
    out.height = height;
    out.rgba.resize(pixelCount * 4u);
    const std::size_t rowBytes = static_cast<std::size_t>(width) * 4u;
    for (std::uint32_t y = 0; y < height; ++y) {
        const std::uint32_t srcY = topOrigin ? y : (height - 1u - y);
        std::memcpy(
            out.rgba.data() + static_cast<std::size_t>(y) * rowBytes,
            rawRgba.data() + static_cast<std::size_t>(srcY) * rowBytes,
            rowBytes);
    }
    return true;
}

} // namespace

std::vector<std::uint8_t> TextureLoader::DecodeBase64(std::string_view encoded) {
    static constexpr std::int8_t kLut[256] = {
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,62,-1,-1,-1,63,
        52,53,54,55,56,57,58,59,60,61,-1,-1,-1,-1,-1,-1,
        -1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,
        15,16,17,18,19,20,21,22,23,24,25,-1,-1,-1,-1,-1,
        -1,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,
        41,42,43,44,45,46,47,48,49,50,51,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1};

    std::vector<std::uint8_t> out;
    out.reserve(encoded.size() * 3u / 4u);
    int val = 0;
    int valb = -8;
    for (unsigned char c : encoded) {
        if (c == '=') break;
        const std::int8_t d = kLut[c];
        if (d < 0) continue;
        val = (val << 6) + d;
        valb += 6;
        if (valb >= 0) {
            out.push_back(static_cast<std::uint8_t>((val >> valb) & 0xFF));
            valb -= 8;
        }
    }
    return out;
}

bool TextureLoader::LoadFromFile(
    const std::filesystem::path& path,
    TextureImageData& outImage,
    std::string* outError) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in.is_open()) {
        if (outError) *outError = "Failed to open texture file: " + path.string();
        return false;
    }
    const auto sz = in.tellg();
    if (sz <= 0) {
        if (outError) *outError = "Texture file is empty: " + path.string();
        return false;
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(sz));
    in.seekg(0, std::ios::beg);
    in.read(reinterpret_cast<char*>(bytes.data()), sz);
    if (!in.good() && !in.eof()) {
        if (outError) *outError = "Failed reading texture file: " + path.string();
        return false;
    }
    return LoadFromMemory(bytes.data(), bytes.size(), outImage, outError);
}

bool TextureLoader::LoadFromMemory(
    const std::uint8_t* bytes,
    std::size_t size,
    TextureImageData& outImage,
    std::string* outError) {
    outImage = TextureImageData{};
    if (!bytes || size < 4u) {
        if (outError) *outError = "Image buffer is empty";
        return false;
    }

    // 1. PNG signature
    if (size >= 8u && bytes[0] == 0x89u && bytes[1] == 'P' && bytes[2] == 'N' && bytes[3] == 'G') {
        return DecodePng(bytes, size, outImage, outError);
    }
    // 2. BMP signature
    if (size >= 54u && bytes[0] == 'B' && bytes[1] == 'M') {
        return DecodeBmp(bytes, size, outImage, outError);
    }
    // 3. PPM / PGM signature
    if (bytes[0] == 'P' && (bytes[1] == '6' || bytes[1] == '3' || bytes[1] == '5')) {
        return DecodePpm(bytes, size, outImage, outError);
    }
    // 4. TGA (no magic header, validate fields strictly)
    if (DecodeTga(bytes, size, outImage, outError)) {
        return true;
    }

    if (outError && outError->empty()) {
        *outError = "Unrecognized or unsupported image format (supported: PNG, BMP, TGA, PPM/PGM)";
    }
    return false;
}

bool TextureLoader::LoadFromDataUri(
    std::string_view dataUri,
    TextureImageData& outImage,
    std::string* outError) {
    const std::size_t marker = dataUri.find(";base64,");
    if (dataUri.substr(0, 5) != "data:" || marker == std::string_view::npos) {
        if (outError) *outError = "Invalid base64 image data URI";
        return false;
    }
    const std::vector<std::uint8_t> decoded = DecodeBase64(dataUri.substr(marker + 8u));
    if (decoded.empty()) {
        if (outError) *outError = "Empty base64 image payload";
        return false;
    }
    return LoadFromMemory(decoded.data(), decoded.size(), outImage, outError);
}

TextureImageData TextureLoader::MakeSolidColor(
    std::uint32_t width,
    std::uint32_t height,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b,
    std::uint8_t a) {
    TextureImageData img;
    img.width = std::max<std::uint32_t>(1u, width);
    img.height = std::max<std::uint32_t>(1u, height);
    const std::size_t count = static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.height);
    img.rgba.resize(count * 4u);
    for (std::size_t i = 0; i < count; ++i) {
        img.rgba[i * 4u + 0u] = r;
        img.rgba[i * 4u + 1u] = g;
        img.rgba[i * 4u + 2u] = b;
        img.rgba[i * 4u + 3u] = a;
    }
    return img;
}

TextureImageData TextureLoader::MakeCheckerboard(
    std::uint32_t width,
    std::uint32_t height,
    std::uint32_t cellSize) {
    TextureImageData img;
    img.width = std::max<std::uint32_t>(2u, width);
    img.height = std::max<std::uint32_t>(2u, height);
    const std::uint32_t cs = std::max<std::uint32_t>(1u, cellSize);
    img.rgba.resize(static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.height) * 4u);
    for (std::uint32_t y = 0; y < img.height; ++y) {
        for (std::uint32_t x = 0; x < img.width; ++x) {
            const bool odd = (((x / cs) + (y / cs)) & 1u) != 0u;
            const std::size_t idx = (static_cast<std::size_t>(y) * img.width + x) * 4u;
            img.rgba[idx + 0u] = odd ? 225u : 64u;
            img.rgba[idx + 1u] = odd ? 225u : 64u;
            img.rgba[idx + 2u] = odd ? 235u : 78u;
            img.rgba[idx + 3u] = 255u;
        }
    }
    return img;
}

bool TextureLoader::EncodePng(const TextureImageData& image, std::vector<std::uint8_t>& outBytes) {
    outBytes.clear();
    if (!image.Valid()) return false;

    static constexpr std::uint8_t kSig[8] = {0x89u, 'P', 'N', 'G', 0x0Du, 0x0Au, 0x1Au, 0x0Au};
    outBytes.insert(outBytes.end(), kSig, kSig + 8u);

    auto appendChunk = [&](const char type[4], const std::uint8_t* data, std::size_t len) {
        AppendBe32(outBytes, static_cast<std::uint32_t>(len));
        const std::size_t typeOffset = outBytes.size();
        outBytes.insert(outBytes.end(), reinterpret_cast<const std::uint8_t*>(type), reinterpret_cast<const std::uint8_t*>(type) + 4u);
        if (len > 0u && data) {
            outBytes.insert(outBytes.end(), data, data + len);
        }
        const std::uint32_t crc = ComputeCrc32(outBytes.data() + typeOffset, 4u + len);
        AppendBe32(outBytes, crc);
    };

    // IHDR (8-bit RGBA, non-interlaced)
    std::vector<std::uint8_t> ihdr;
    AppendBe32(ihdr, image.width);
    AppendBe32(ihdr, image.height);
    ihdr.push_back(8u); // bit depth
    ihdr.push_back(6u); // RGBA
    ihdr.push_back(0u); // deflate
    ihdr.push_back(0u); // filter
    ihdr.push_back(0u); // no interlace
    appendChunk("IHDR", ihdr.data(), ihdr.size());

    // Build filtered scanlines (filter type 0 = None)
    const std::size_t rowBytes = static_cast<std::size_t>(image.width) * 4u;
    std::vector<std::uint8_t> raw;
    raw.reserve(static_cast<std::size_t>(image.height) * (rowBytes + 1u));
    for (std::uint32_t y = 0; y < image.height; ++y) {
        raw.push_back(0u);
        const std::uint8_t* row = image.rgba.data() + static_cast<std::size_t>(y) * rowBytes;
        raw.insert(raw.end(), row, row + rowBytes);
    }

    // Wrap raw scanlines in valid zlib stored blocks (chunked at max 65535 bytes)
    std::vector<std::uint8_t> zlib;
    zlib.push_back(0x78u);
    zlib.push_back(0x01u);
    std::size_t offset = 0;
    while (offset < raw.size() || offset == 0u) {
        const std::size_t remain = raw.size() - offset;
        const std::uint16_t blkLen = static_cast<std::uint16_t>(std::min<std::size_t>(remain, 65535u));
        const bool isLast = (offset + blkLen >= raw.size());
        zlib.push_back(isLast ? 0x01u : 0x00u);
        zlib.push_back(static_cast<std::uint8_t>(blkLen & 0xFFu));
        zlib.push_back(static_cast<std::uint8_t>((blkLen >> 8u) & 0xFFu));
        const std::uint16_t nlen = static_cast<std::uint16_t>(~blkLen);
        zlib.push_back(static_cast<std::uint8_t>(nlen & 0xFFu));
        zlib.push_back(static_cast<std::uint8_t>((nlen >> 8u) & 0xFFu));
        zlib.insert(zlib.end(), raw.data() + offset, raw.data() + offset + blkLen);
        offset += blkLen;
        if (isLast) break;
    }
    AppendBe32(zlib, ComputeAdler32(raw.data(), raw.size()));
    appendChunk("IDAT", zlib.data(), zlib.size());
    appendChunk("IEND", nullptr, 0u);
    return true;
}

namespace {

[[nodiscard]] std::string_view TrimImportSv(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) {
        s.remove_prefix(1u);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) {
        s.remove_suffix(1u);
    }
    return s;
}

[[nodiscard]] std::string_view StripImportQuotes(std::string_view s) noexcept {
    s = TrimImportSv(s);
    if (s.size() >= 2u && ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) {
        return s.substr(1u, s.size() - 2u);
    }
    return s;
}

[[nodiscard]] std::string ExtractImportAttr(std::string_view line, std::string_view key) {
    const std::string pat = std::string(key) + "=";
    std::size_t searchPos = 0u;
    while (searchPos < line.size()) {
        const std::size_t p = line.find(pat, searchPos);
        if (p == std::string_view::npos) return {};
        if (p == 0u || line[p - 1u] == ' ' || line[p - 1u] == '\t') {
            std::string_view rest = line.substr(p + pat.size());
            if (!rest.empty() && (rest.front() == '"' || rest.front() == '\'')) {
                const char q = rest.front();
                const std::size_t endQ = rest.find(q, 1u);
                if (endQ != std::string_view::npos) {
                    return std::string(rest.substr(1u, endQ - 1u));
                }
            }
            const std::size_t sp = rest.find_first_of(" \t");
            return std::string(sp == std::string_view::npos ? rest : rest.substr(0u, sp));
        }
        searchPos = p + 1u;
    }
    return {};
}

[[nodiscard]] bool ParseImportTuple4Floats(std::string_view csv, float (&out)[4]) noexcept {
    csv = StripImportQuotes(csv);
    if (csv.empty()) return false;
    int idx = 0;
    std::size_t pos = 0u;
    while (pos <= csv.size() && idx < 4) {
        const std::size_t cm = csv.find(',', pos);
        const std::string part(TrimImportSv(cm == std::string_view::npos ? csv.substr(pos) : csv.substr(pos, cm - pos)));
        if (part.empty()) return false;
        char* ep = nullptr;
        const float v = std::strtof(part.c_str(), &ep);
        if (ep == part.c_str() || !std::isfinite(v)) return false;
        out[idx++] = v;
        if (cm == std::string_view::npos) break;
        pos = cm + 1u;
    }
    return idx == 4;
}

[[nodiscard]] bool ParseImportTuple4Ints(std::string_view csv, int (&out)[4]) noexcept {
    float fv[4]{};
    if (!ParseImportTuple4Floats(csv, fv)) return false;
    for (int i = 0; i < 4; ++i) {
        out[i] = static_cast<int>(std::lround(fv[i]));
    }
    return true;
}

[[nodiscard]] constexpr std::uint64_t HashSliceName64(std::string_view text) noexcept {
    std::uint64_t h = 14695981039346656037ULL;
    for (const char ch : text) {
        h ^= static_cast<std::uint64_t>(static_cast<std::uint8_t>(ch));
        h *= 1099511628211ULL;
    }
    return h;
}

} // namespace

void TextureImportMetadata::RebuildSliceIndex() {
    sliceIndexByHash.clear();
    sliceIndexByHash.reserve(slices.size());
    for (std::size_t i = 0u; i < slices.size(); ++i) {
        slices[i].nameHash64 = HashSliceName64(slices[i].name);
        sliceIndexByHash[slices[i].nameHash64] = i;
    }
}

const TextureAtlasSlice* TextureImportMetadata::FindSlice(std::string_view sliceName) const noexcept {
    if (sliceName.empty()) return nullptr;
    if (!sliceIndexByHash.empty()) {
        const std::uint64_t h = HashSliceName64(sliceName);
        if (const auto it = sliceIndexByHash.find(h); it != sliceIndexByHash.end() && it->second < slices.size()) {
            if (slices[it->second].name == sliceName) return &slices[it->second];
        }
    }
    for (const auto& s : slices) {
        if (s.name == sliceName) return &s;
    }
    return nullptr;
}

const TextureAtlasSlice* TextureImportMetadata::FindSliceByHash(std::uint64_t hash64, std::string_view sliceName) const noexcept {
    if (hash64 != 0u && !sliceIndexByHash.empty()) {
        if (const auto it = sliceIndexByHash.find(hash64); it != sliceIndexByHash.end() && it->second < slices.size()) {
            const auto& s = slices[it->second];
            if (sliceName.empty() || s.name == sliceName) return &s;
        }
    }
    return sliceName.empty() ? nullptr : FindSlice(sliceName);
}

const TileImportMetadata* TextureImportMetadata::FindTile(int tileId) const noexcept {
    if (tileId <= 0) return nullptr;
    for (const auto& t : tiles) {
        if (t.tileId == tileId) return &t;
    }
    return nullptr;
}

bool TextureLoader::ParseImportMetadata(std::string_view text, TextureImportMetadata& outMeta) {
    outMeta = TextureImportMetadata{};
    bool sawAny = false;
    std::size_t pos = 0u;
    while (pos <= text.size()) {
        const std::size_t nl = text.find('\n', pos);
        std::string_view line = (nl == std::string_view::npos) ? text.substr(pos) : text.substr(pos, nl - pos);
        pos = (nl == std::string_view::npos) ? text.size() + 1u : nl + 1u;
        line = TrimImportSv(line);
        if (line.empty() || line.front() == '#') continue;

        if (line.rfind("@aero-import", 0) == 0) {
            sawAny = true;
            continue;
        }
        if (line.rfind("@aero-spritesheet", 0) == 0) {
            sawAny = true;
            const std::string tw = ExtractImportAttr(line, "tex_w");
            const std::string th = ExtractImportAttr(line, "tex_h");
            if (!tw.empty()) outMeta.texW = std::max(0, std::atoi(tw.c_str()));
            if (!th.empty()) outMeta.texH = std::max(0, std::atoi(th.c_str()));
            const std::string ns = ExtractImportAttr(line, "nine_slice");
            if (!ns.empty() && ParseImportTuple4Floats(ns, outMeta.nineSliceBordersPx)) {
                outMeta.hasNineSlice = true;
            }
            continue;
        }
        if (line.rfind("@aero-tileset", 0) == 0) {
            sawAny = true;
            const std::string cs = ExtractImportAttr(line, "cols");
            const std::string rs = ExtractImportAttr(line, "rows");
            if (!cs.empty()) outMeta.gridCols = std::max(0, std::atoi(cs.c_str()));
            if (!rs.empty()) outMeta.gridRows = std::max(0, std::atoi(rs.c_str()));
            continue;
        }
        if (line.rfind("@tile ", 0) == 0 || line.rfind("tile ", 0) == 0) {
            sawAny = true;
            TileImportMetadata tm{};
            const std::string idStr = ExtractImportAttr(line, "id");
            tm.tileId = idStr.empty() ? 0 : std::atoi(idStr.c_str());
            if (tm.tileId <= 0) continue;
            tm.name = ExtractImportAttr(line, "name");
            const std::string colStr = ExtractImportAttr(line, "col");
            if (colStr == "none") tm.collisionKind = TileCollisionKind::None;
            else if (colStr == "full") tm.collisionKind = TileCollisionKind::FullRect;
            else if (colStr == "custom") tm.collisionKind = TileCollisionKind::CustomRect;
            else if (colStr == "slope_l") tm.collisionKind = TileCollisionKind::SlopeLeft;
            else if (colStr == "slope_r") tm.collisionKind = TileCollisionKind::SlopeRight;
            else if (colStr == "poly") tm.collisionKind = TileCollisionKind::Polygon;
            else tm.collisionKind = TileCollisionKind::Inherit;

            const std::string boxStr = ExtractImportAttr(line, "box");
            if (!boxStr.empty()) {
                (void)ParseImportTuple4Floats(boxStr, tm.colBox);
            }
            const std::string polyStr = ExtractImportAttr(line, "poly");
            if (!polyStr.empty()) {
                std::size_t pPos = 0u;
                while (pPos <= polyStr.size()) {
                    const std::size_t cm = polyStr.find(',', pPos);
                    const std::string tok(cm == std::string_view::npos ? polyStr.substr(pPos) : polyStr.substr(pPos, cm - pPos));
                    char* ep = nullptr;
                    const float val = std::strtof(tok.c_str(), &ep);
                    if (ep != tok.c_str() && std::isfinite(val)) {
                        tm.colPolygon.push_back(std::clamp(val, 0.0f, 1.0f));
                    }
                    if (cm == std::string_view::npos) break;
                    pPos = cm + 1u;
                }
            }
            auto attrBool = [&](std::string_view key, bool defV) {
                const std::string av = ExtractImportAttr(line, key);
                if (av.empty()) return defV;
                return (av == "1" || av == "true" || av == "True");
            };
            tm.oneWay = attrBool("oneway", false);
            if (const std::string clStr = ExtractImportAttr(line, "clayer"); !clStr.empty()) {
                tm.collisionLayer = static_cast<std::uint32_t>(std::max(0L, std::atol(clStr.c_str())));
            }
            tm.walkable = attrBool("walk", true);
            tm.buildable = attrBool("build", true);
            tm.blocksVision = attrBool("vis", false);
            tm.hazard = attrBool("haz", false);
            tm.liquid = attrBool("liq", false);
            tm.ramp = attrBool("ramp", false);
            if (const std::string costStr = ExtractImportAttr(line, "cost"); !costStr.empty()) {
                char* ep = nullptr;
                const float cv = std::strtof(costStr.c_str(), &ep);
                if (ep != costStr.c_str() && std::isfinite(cv) && cv >= 0.0f) tm.moveCost = cv;
            }
            tm.terrainTag = ExtractImportAttr(line, "tag");
            if (const std::string tsStr = ExtractImportAttr(line, "tset"); !tsStr.empty()) {
                tm.terrainSet = std::max(0, std::atoi(tsStr.c_str()));
            }
            if (const std::string bStr = ExtractImportAttr(line, "bits"); !bStr.empty()) {
                tm.bitmask = std::max(0, std::atoi(bStr.c_str()));
            }
            bool replaced = false;
            for (auto& ex : outMeta.tiles) {
                if (ex.tileId == tm.tileId) { ex = tm; replaced = true; break; }
            }
            if (!replaced) outMeta.tiles.push_back(std::move(tm));
            continue;
        }
        if (line.rfind("@slice ", 0) == 0 || line.rfind("slice ", 0) == 0) {
            sawAny = true;
            TextureAtlasSlice s{};
            s.name = ExtractImportAttr(line, "name");
            std::string rectStr = ExtractImportAttr(line, "rect");
            if (rectStr.empty()) rectStr = ExtractImportAttr(line, "px");
            int px[4]{};
            if (!rectStr.empty() && ParseImportTuple4Ints(rectStr, px)) {
                s.pxX = px[0];
                s.pxY = px[1];
                s.pxW = px[2];
                s.pxH = px[3];
                s.hasPixelRect = (s.pxW > 0 && s.pxH > 0);
            }
            const std::string uvStr = ExtractImportAttr(line, "uv");
            float uv[4]{};
            if (!uvStr.empty() && ParseImportTuple4Floats(uvStr, uv)) {
                s.u0 = uv[0];
                s.v0 = uv[1];
                s.u1 = uv[2];
                s.v1 = uv[3];
                s.hasExplicitUv = true;
            }
            const std::string pivStr = ExtractImportAttr(line, "pivot");
            if (!pivStr.empty()) {
                const std::size_t cm = pivStr.find(',');
                if (cm != std::string::npos) {
                    const std::string pxStr = std::string(TrimImportSv(std::string_view(pivStr).substr(0u, cm)));
                    const std::string pyStr = std::string(TrimImportSv(std::string_view(pivStr).substr(cm + 1u)));
                    char* ep0 = nullptr;
                    char* ep1 = nullptr;
                    const float pxVal = std::strtof(pxStr.c_str(), &ep0);
                    const float pyVal = std::strtof(pyStr.c_str(), &ep1);
                    if (!pxStr.empty() && !pyStr.empty() &&
                        ep0 == pxStr.c_str() + pxStr.size() &&
                        ep1 == pyStr.c_str() + pyStr.size() &&
                        std::isfinite(pxVal) && std::isfinite(pyVal)) {
                        s.pivotX = std::clamp(pxVal, 0.0f, 1.0f);
                        s.pivotY = std::clamp(pyVal, 0.0f, 1.0f);
                        s.hasPivot = true;
                    }
                }
            }
            std::string nsStr = ExtractImportAttr(line, "nine_slice");
            if (nsStr.empty()) nsStr = ExtractImportAttr(line, "nineSlice");
            if (nsStr.empty()) nsStr = ExtractImportAttr(line, "borders");
            if (!nsStr.empty() && ParseImportTuple4Floats(nsStr, s.nineSliceBordersPx)) {
                s.hasNineSlice = true;
            }
            if (!s.name.empty() && (s.hasPixelRect || s.hasExplicitUv)) {
                outMeta.slices.push_back(std::move(s));
            }
            continue;
        }

        const std::size_t eq = line.find('=');
        if (eq != std::string_view::npos) {
            const std::string_view k = TrimImportSv(line.substr(0u, eq));
            const std::string_view v = StripImportQuotes(line.substr(eq + 1u));
            if (k == "filter" || k == "filter_mode") {
                sawAny = true;
                outMeta.nearestFilter = (v == "nearest" || v == "Nearest" || v == "point" || v == "Point");
            } else if (k == "wrap" || k == "wrap_mode") {
                sawAny = true;
                outMeta.clampWrap = (v == "clamp" || v == "Clamp");
            } else if (k == "srgb") {
                sawAny = true;
                outMeta.srgb = (v == "true" || v == "1");
            } else if (k == "ppu" || k == "pixels_per_unit" || k == "pixelsPerUnit") {
                sawAny = true;
                const std::string tmp(v);
                char* ep = nullptr;
                const float f = std::strtof(tmp.c_str(), &ep);
                if (ep != tmp.c_str() && std::isfinite(f) && f > 0.0f) {
                    outMeta.pixelsPerUnit = f;
                }
            } else if (k == "tex_w" || k == "texW") {
                outMeta.texW = std::max(0, std::atoi(std::string(v).c_str()));
            } else if (k == "tex_h" || k == "texH") {
                outMeta.texH = std::max(0, std::atoi(std::string(v).c_str()));
            } else if (k == "gridCols" || k == "grid_cols") {
                outMeta.gridCols = std::clamp(std::atoi(std::string(v).c_str()), 1, 256);
            } else if (k == "gridRows" || k == "grid_rows") {
                outMeta.gridRows = std::clamp(std::atoi(std::string(v).c_str()), 1, 256);
            } else if (k == "nine_slice" || k == "nineSlice" || k == "nine_slice_borders" ||
                       k == "nineSliceBorders" || k == "borders") {
                if (ParseImportTuple4Floats(v, outMeta.nineSliceBordersPx)) {
                    sawAny = true;
                    outMeta.hasNineSlice = true;
                }
            } else if (k == "guid" || k == "importer") {
                sawAny = true;
            }
        }
    }

    outMeta.RebuildSliceIndex();

    // Auto-derive 9-slice borders from SpriteSheetSlicer::SliceNinePatch regions when present
    if (!outMeta.hasNineSlice && outMeta.slices.size() >= 9u) {
        const TextureAtlasSlice* tl = outMeta.FindSlice("slice9_top_left");
        const TextureAtlasSlice* br = outMeta.FindSlice("slice9_bottom_right");
        if (tl && br && tl->hasPixelRect && br->hasPixelRect) {
            outMeta.nineSliceBordersPx[0] = static_cast<float>(std::max(0, tl->pxW));
            outMeta.nineSliceBordersPx[1] = static_cast<float>(std::max(0, tl->pxH));
            outMeta.nineSliceBordersPx[2] = static_cast<float>(std::max(0, br->pxW));
            outMeta.nineSliceBordersPx[3] = static_cast<float>(std::max(0, br->pxH));
            if (outMeta.nineSliceBordersPx[0] > 0.0f || outMeta.nineSliceBordersPx[1] > 0.0f ||
                outMeta.nineSliceBordersPx[2] > 0.0f || outMeta.nineSliceBordersPx[3] > 0.0f) {
                outMeta.hasNineSlice = true;
            }
        }
    }

    outMeta.valid = sawAny;
    return sawAny;
}

bool TextureLoader::LoadImportMetadataForTexture(
    const std::filesystem::path& texturePath,
    TextureImportMetadata& outMeta) {
    outMeta = TextureImportMetadata{};
    if (texturePath.empty()) return false;
    std::filesystem::path importPath = texturePath;
    if (importPath.extension() != ".import") {
        importPath = std::filesystem::path(texturePath.string() + ".import");
    }
    std::ifstream in(importPath, std::ios::binary);
    if (!in.is_open()) return false;
    std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return ParseImportMetadata(content, outMeta);
}

} // namespace aero_engine
