#include "protocol.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace kompi {

namespace {

inline void writeU16LE(uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

inline void writeU32LE(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

inline void writeU64LE(uint8_t* dst, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        dst[i] = static_cast<uint8_t>((v >> (i * 8)) & 0xFFU);
    }
}

inline uint16_t readU16LE(const uint8_t* src) {
    return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline uint32_t readU32LE(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

inline uint64_t readU64LE(const uint8_t* src) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<uint64_t>(src[i]) << (i * 8);
    }
    return v;
}

// Compact FIPS 180-4 SHA-256 implementation for portable MAC -> 128-bit hex ID mapping.
struct Sha256 {
    uint32_t state[8];
    uint64_t bitlen;
    uint8_t data[64];
    size_t datalen;

    static inline uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }
    static inline uint32_t ch(uint32_t x, uint32_t y, uint32_t z) { return (x & y) ^ (~x & z); }
    static inline uint32_t maj(uint32_t x, uint32_t y, uint32_t z) { return (x & y) ^ (x & z) ^ (y & z); }
    static inline uint32_t ep0(uint32_t x) { return rotr(x, 2) ^ rotr(x, 13) ^ rotr(x, 22); }
    static inline uint32_t ep1(uint32_t x) { return rotr(x, 6) ^ rotr(x, 11) ^ rotr(x, 25); }
    static inline uint32_t sig0(uint32_t x) { return rotr(x, 7) ^ rotr(x, 18) ^ (x >> 3); }
    static inline uint32_t sig1(uint32_t x) { return rotr(x, 17) ^ rotr(x, 19) ^ (x >> 10); }

    void transform() {
        static const uint32_t k[64] = {
            0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
            0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
            0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
            0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
            0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
            0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
            0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
            0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U
        };
        uint32_t m[64];
        for (int i = 0, j = 0; i < 16; ++i, j += 4) {
            m[i] = (static_cast<uint32_t>(data[j]) << 24) |
                   (static_cast<uint32_t>(data[j + 1]) << 16) |
                   (static_cast<uint32_t>(data[j + 2]) << 8) |
                   static_cast<uint32_t>(data[j + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            m[i] = sig1(m[i - 2]) + m[i - 7] + sig0(m[i - 15]) + m[i - 16];
        }
        uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
        uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
        for (int i = 0; i < 64; ++i) {
            uint32_t t1 = h + ep1(e) + ch(e, f, g) + k[i] + m[i];
            uint32_t t2 = ep0(a) + maj(a, b, c);
            h = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + t2;
        }
        state[0] += a; state[1] += b; state[2] += c; state[3] += d;
        state[4] += e; state[5] += f; state[6] += g; state[7] += h;
    }

    void init() {
        datalen = 0;
        bitlen = 0;
        state[0] = 0x6a09e667U; state[1] = 0xbb67ae85U; state[2] = 0x3c6ef372U; state[3] = 0xa54ff53aU;
        state[4] = 0x510e527fU; state[5] = 0x9b05688cU; state[6] = 0x1f83d9abU; state[7] = 0x5be0cd19U;
    }

    void update(const uint8_t* in, size_t len) {
        for (size_t i = 0; i < len; ++i) {
            data[datalen++] = in[i];
            if (datalen == 64) {
                transform();
                bitlen += 512;
                datalen = 0;
            }
        }
    }

    void finish(uint8_t hash[32]) {
        size_t i = datalen;
        if (datalen < 56) {
            data[i++] = 0x80;
            while (i < 56) data[i++] = 0x00;
        } else {
            data[i++] = 0x80;
            while (i < 64) data[i++] = 0x00;
            transform();
            std::memset(data, 0, 56);
        }
        bitlen += datalen * 8ULL;
        for (int b = 0; b < 8; ++b) {
            data[63 - b] = static_cast<uint8_t>((bitlen >> (b * 8)) & 0xFFU);
        }
        transform();
        for (int w = 0; w < 8; ++w) {
            hash[w * 4 + 0] = static_cast<uint8_t>((state[w] >> 24) & 0xFFU);
            hash[w * 4 + 1] = static_cast<uint8_t>((state[w] >> 16) & 0xFFU);
            hash[w * 4 + 2] = static_cast<uint8_t>((state[w] >> 8) & 0xFFU);
            hash[w * 4 + 3] = static_cast<uint8_t>(state[w] & 0xFFU);
        }
    }
};

}  // namespace

uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000U) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

int16_t altitudeMetersToHalfMeters(double altM) {
    if (!std::isfinite(altM)) return 0;
    if (altM > 16383.5) altM = 16383.5;
    if (altM < -16384.0) altM = -16384.0;
    long long half = std::llround(altM * 2.0);
    if (half > 32767) half = 32767;
    if (half < -32768) half = -32768;
    return static_cast<int16_t>(half);
}

double halfMetersToAltitudeMeters(int16_t halfM) {
    return static_cast<double>(halfM) * 0.5;
}

void encodePacket(MeshPacket pkt, uint8_t out27[MESH_PACKET_SIZE]) {
    out27[0] = pkt.magic_ver;
    out27[1] = pkt.ttl_flags;
    out27[2] = pkt.seq;
    std::memcpy(&out27[3], pkt.node_id, 6);

    if (pkt.magic_ver == PKT_MAGIC_TELEMETRY || pkt.magic_ver == PKT_MAGIC_MASTER_BEACON) {
        int32_t lat = pkt.lat_e6;
        if (lat > 90000000) lat = 90000000;
        if (lat < -90000000) lat = -90000000;
        int32_t lon = pkt.lon_e6;
        if (lon > 180000000) lon = 180000000;
        if (lon < -180000000) lon = -180000000;
        uint8_t bat = (pkt.battery > 100) ? 100 : pkt.battery;

        uint64_t packed = (static_cast<uint64_t>(static_cast<uint32_t>(lat)) & 0x0FFFFFFFULL) |
                          ((static_cast<uint64_t>(static_cast<uint32_t>(lon)) & 0x1FFFFFFFULL) << 28) |
                          ((static_cast<uint64_t>(bat) & 0x7FULL) << 57);
        writeU64LE(&out27[9], packed);
        writeU16LE(&out27[17], static_cast<uint16_t>(pkt.alt_half_m));
    } else {
        writeU32LE(&out27[9], static_cast<uint32_t>(pkt.lat_e6));
        writeU32LE(&out27[13], static_cast<uint32_t>(pkt.lon_e6));
        out27[17] = pkt.battery;
        out27[18] = 0;
    }

    writeU32LE(&out27[19], pkt.ts_sec);
    writeU16LE(&out27[23], pkt.net_id);
    uint16_t crc = crc16_ccitt(out27, 25);
    writeU16LE(&out27[25], crc);
}

bool decodeAndValidatePacket(const uint8_t* buf, size_t len, uint16_t expectedNetId, MeshPacket& outPkt) {
    if (!buf || len != MESH_PACKET_SIZE) {
        return false;
    }
    if (buf[0] != PKT_MAGIC_TELEMETRY &&
        buf[0] != PKT_MAGIC_MASTER_BEACON &&
        buf[0] != PKT_MAGIC_CONTROL &&
        buf[0] != PKT_MAGIC_NODE_INFO) {
        return false;
    }
    uint16_t rxCrc = readU16LE(&buf[25]);
    uint16_t calcCrc = crc16_ccitt(buf, 25);
    if (rxCrc != calcCrc) {
        return false;
    }
    uint16_t netId = readU16LE(&buf[23]);
    if (netId != expectedNetId) {
        return false;
    }

    outPkt = MeshPacket{};
    outPkt.magic_ver = buf[0];
    outPkt.ttl_flags = buf[1];
    outPkt.seq = buf[2];
    std::memcpy(outPkt.node_id, &buf[3], 6);

    if (outPkt.magic_ver == PKT_MAGIC_TELEMETRY || outPkt.magic_ver == PKT_MAGIC_MASTER_BEACON) {
        uint64_t packed = readU64LE(&buf[9]);
        uint32_t raw28 = static_cast<uint32_t>(packed & 0x0FFFFFFFULL);
        if (raw28 & 0x08000000UL) raw28 |= 0xF0000000UL;
        outPkt.lat_e6 = static_cast<int32_t>(raw28);

        uint32_t raw29 = static_cast<uint32_t>((packed >> 28) & 0x1FFFFFFFULL);
        if (raw29 & 0x10000000UL) raw29 |= 0xE0000000UL;
        outPkt.lon_e6 = static_cast<int32_t>(raw29);

        outPkt.battery = static_cast<uint8_t>((packed >> 57) & 0x7FULL);
        outPkt.alt_half_m = static_cast<int16_t>(readU16LE(&buf[17]));
    } else {
        outPkt.lat_e6 = static_cast<int32_t>(readU32LE(&buf[9]));
        outPkt.lon_e6 = static_cast<int32_t>(readU32LE(&buf[13]));
        outPkt.battery = buf[17];
        outPkt.alt_half_m = 0;
    }

    outPkt.ts_sec = readU32LE(&buf[19]);
    outPkt.net_id = netId;
    outPkt.crc16 = rxCrc;
    return true;
}

void macToDeviceIdHex(const uint8_t mac[6], char out33[33]) {
    static const char HEX[] = "0123456789ABCDEF";
    Sha256 ctx;
    ctx.init();
    ctx.update(mac, 6);
    uint8_t digest[32];
    ctx.finish(digest);

    for (size_t i = 0; i < 16; ++i) {
        out33[i * 2] = HEX[(digest[i] >> 4) & 0x0FU];
        out33[i * 2 + 1] = HEX[digest[i] & 0x0FU];
    }
    out33[32] = '\0';
}

void macToShortSuffix(const uint8_t mac[6], char out5[5]) {
    static const char HEX[] = "0123456789ABCDEF";
    out5[0] = HEX[(mac[4] >> 4) & 0x0FU];
    out5[1] = HEX[mac[4] & 0x0FU];
    out5[2] = HEX[(mac[5] >> 4) & 0x0FU];
    out5[3] = HEX[mac[5] & 0x0FU];
    out5[4] = '\0';
}

int8_t gc1109TargetDbmToSx1262Power(int8_t targetDbm) {
    // Heltec WiFi LoRa 32 V4 (GC1109 FEM + 17 dB Pi-attenuator) empirical fit
    // from Heltec_ESP32-master/src/driver/sx126x.c
    double p = static_cast<double>(targetDbm);
    double raw = std::floor(0.0004 * p * p * p - 0.011 * p * p + 1.0866 * p - 11.365);
    if (raw > 20.0) raw = 20.0;
    if (raw < -9.0) raw = -9.0;
    return static_cast<int8_t>(raw);
}

namespace {

template <size_t N>
int8_t convertKct8103lGainTable(int8_t targetDbm, const uint16_t (&txGain)[N]) {
    int p = static_cast<int>(targetDbm);
    for (size_t radioDbm = 0; radioDbm < N; ++radioDbm) {
        int total = static_cast<int>(radioDbm) + static_cast<int>(txGain[radioDbm]);
        if ((total > p) || ((radioDbm == N - 1) && (total <= p))) {
            p -= static_cast<int>(txGain[radioDbm]);
            break;
        }
    }
    if (p > 22) p = 22;
    if (p < -9) p = -9;
    return static_cast<int8_t>(p);
}

}  // namespace

int8_t kct8103lTargetDbmToSx1262Power(int8_t targetDbm) {
    // Heltec WiFi LoRa 32 V4.3 (KCT8103L FEM) powerConversion table
    // from Heltec_ESP32-master/src/driver/sx126x.c
    static const uint16_t kct8103l_tx_gain[] = {
        13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 13,
        13, 13, 13, 12, 12, 11, 11, 10, 9,  8,  7
    };
    return convertKct8103lGainTable(targetDbm, kct8103l_tx_gain);
}

int8_t kct8103lTrackerV2TargetDbmToSx1262Power(int8_t targetDbm) {
    // Heltec Wireless Tracker V2 (KCT8103L FEM) powerConversion table
    // from Heltec_ESP32/src/driver/sx126x.c
    static const uint16_t kct8103l_tx_gain[] = {
        14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14,
        13, 13, 13, 12, 12, 11, 10, 9,  8,  7
    };
    return convertKct8103lGainTable(targetDbm, kct8103l_tx_gain);
}

uint32_t packFirmwareVersion(uint8_t major, uint8_t minor, uint8_t patch, uint8_t hwRev) {
    return (static_cast<uint32_t>(major) << 24) |
           (static_cast<uint32_t>(minor) << 16) |
           (static_cast<uint32_t>(patch) << 8) |
           static_cast<uint32_t>(hwRev);
}

void unpackFirmwareVersion(
    uint32_t packed,
    uint8_t& major,
    uint8_t& minor,
    uint8_t& patch,
    uint8_t& hwRev) {
    major = static_cast<uint8_t>((packed >> 24) & 0xFFU);
    minor = static_cast<uint8_t>((packed >> 16) & 0xFFU);
    patch = static_cast<uint8_t>((packed >> 8) & 0xFFU);
    hwRev = static_cast<uint8_t>(packed & 0xFFU);
}

void formatFirmwareVersion(uint8_t major, uint8_t minor, uint8_t patch, char out16[16]) {
    std::snprintf(out16, 16, "%u.%u.%u",
                  static_cast<unsigned>(major),
                  static_cast<unsigned>(minor),
                  static_cast<unsigned>(patch));
}

}  // namespace kompi
