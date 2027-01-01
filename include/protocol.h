#pragma once

#include <stddef.h>
#include <stdint.h>

namespace kompi {

constexpr uint8_t PKT_MAGIC_TELEMETRY     = 0x11;
constexpr uint8_t PKT_MAGIC_MASTER_BEACON = 0x12;
constexpr uint8_t PKT_MAGIC_CONTROL       = 0x13;
constexpr uint8_t PKT_MAGIC_NODE_INFO     = 0x14;

constexpr uint8_t CTRL_CMD_SET_LORA_MODE   = 0x01;
constexpr uint8_t CTRL_CMD_SET_LORA_REGION = 0x02;
constexpr uint8_t CTRL_CMD_POWER_OFF       = 0x03;

constexpr uint8_t FLAG_IS_MASTER          = 0x10;
constexpr uint8_t FLAG_GPS_VALID          = 0x20;
constexpr uint8_t FLAG_VIA_LORA           = 0x40;
constexpr uint8_t FLAG_ALT_VALID          = 0x80;

constexpr size_t MESH_PACKET_SIZE         = 27;

struct MeshPacket {
    uint8_t  magic_ver;   // 0x11 = Telemetry, 0x12 = Master Beacon
    uint8_t  ttl_flags;   // [3:0] TTL, [4] is_master, [5] gps_valid, [6] via_lora, [7] alt_valid
    uint8_t  seq;         // Rolling sequence number 0..255
    uint8_t  node_id[6];  // ESP32 eFuse MAC address
    int32_t  lat_e6;      // Latitude * 1e6 (or raw 32-bit payload for 0x13/0x14)
    int32_t  lon_e6;      // Longitude * 1e6 (or raw 32-bit payload for 0x13/0x14)
    int16_t  alt_half_m;  // Altitude above MSL in 0.5 m units (-16384.0..+16383.5 m)
    uint8_t  battery;     // 0..100 %
    uint32_t ts_sec;      // UTC Unix epoch in seconds
    uint16_t net_id;      // Network / fleet group ID
    uint16_t crc16;       // CRC-16/CCITT-FALSE over bytes [0..24]

    uint8_t ttl() const { return ttl_flags & 0x0F; }
    void setTtl(uint8_t ttlVal) {
        ttl_flags = static_cast<uint8_t>((ttl_flags & 0xF0U) | (ttlVal & 0x0FU));
    }

    bool isMaster() const { return (ttl_flags & FLAG_IS_MASTER) != 0; }
    bool isGpsValid() const { return (ttl_flags & FLAG_GPS_VALID) != 0; }
    bool isViaLora() const { return (ttl_flags & FLAG_VIA_LORA) != 0; }
    bool isAltValid() const { return (ttl_flags & FLAG_ALT_VALID) != 0; }

    void setFlags(bool master, bool gpsValid, bool viaLora, bool altValid = false) {
        uint8_t f = 0;
        if (master)   f |= FLAG_IS_MASTER;
        if (gpsValid) f |= FLAG_GPS_VALID;
        if (viaLora)  f |= FLAG_VIA_LORA;
        if (altValid) f |= FLAG_ALT_VALID;
        ttl_flags = static_cast<uint8_t>((ttl_flags & 0x0FU) | f);
    }
};

static_assert(MESH_PACKET_SIZE == 27 && (2 + 2 + MESH_PACKET_SIZE) <= 31,
              "MeshPacket + BLE MFG AD header must fit in 31-byte Legacy ADV");

/// Encode/decode GPS altitude in 0.5 m units (clamped to [-16384.0, +16383.5] m).
int16_t altitudeMetersToHalfMeters(double altM);
double halfMetersToAltitudeMeters(int16_t halfM);

/// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
uint16_t crc16_ccitt(const uint8_t* data, size_t len);

/// Serialize packet into 27-byte wire buffer (little-endian) and compute CRC-16.
void encodePacket(MeshPacket pkt, uint8_t out27[MESH_PACKET_SIZE]);

/// Deserialize and validate magic_ver, CRC-16, and expectedNetId.
bool decodeAndValidatePacket(const uint8_t* buf, size_t len, uint16_t expectedNetId, MeshPacket& outPkt);

/// Deterministic 32 uppercase hex character device ID derived from SHA-256(mac[0..5])[0..15].
void macToDeviceIdHex(const uint8_t mac[6], char out33[33]);

/// Short 4 uppercase hex character suffix from last 2 MAC bytes (e.g. "A412").
void macToShortSuffix(const uint8_t mac[6], char out5[5]);

/// Compute SX1262 SetTxParams dBm setting for Heltec WiFi LoRa 32 V4.2 GC1109 FEM + 17 dB Pi-attenuator.
int8_t gc1109TargetDbmToSx1262Power(int8_t targetDbm);

/// Compute SX1262 SetTxParams dBm setting for Heltec WiFi LoRa 32 V4.3 KCT8103L FEM.
int8_t kct8103lTargetDbmToSx1262Power(int8_t targetDbm);

/// Compute SX1262 SetTxParams dBm setting for Heltec Wireless Tracker V2 KCT8103L FEM.
int8_t kct8103lTrackerV2TargetDbmToSx1262Power(int8_t targetDbm);

/// Pack/unpack semver + hardware revision into 32-bit PKT_MAGIC_NODE_INFO payload.
uint32_t packFirmwareVersion(uint8_t major, uint8_t minor, uint8_t patch, uint8_t hwRev = 0);
void unpackFirmwareVersion(uint32_t packed, uint8_t& major, uint8_t& minor, uint8_t& patch, uint8_t& hwRev);
void formatFirmwareVersion(uint8_t major, uint8_t minor, uint8_t patch, char out16[16]);

}  // namespace kompi
