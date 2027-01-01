#pragma once

#include <stdint.h>
#include <string>

#include "config.h"
#include "protocol.h"

namespace kompi {

enum class DeviceRole : uint8_t {
    SLAVE  = 0,
    MASTER = 1,
};

enum class LoraModeConfig : uint8_t {
    AUTO      = 0,
    FORCE_ON  = 1,
    LORA_ONLY = 2,
};

enum class LoraRegion : uint8_t {
    AU915 = 0,
    EU868 = 1,
    US915 = 2,
};

enum class PeerState : uint8_t {
    ACTIVE_BLE    = 0,
    MISSING_BLE   = 1,
    ACTIVE_LORA   = 2,
    STALE_OFFLINE = 3,
};

struct TrackerConfig {
    DeviceRole     role             = DeviceRole::SLAVE;
    uint16_t       netId            = KOMPI_DEFAULT_NET_ID;
    uint32_t       reportIntervalMs = KOMPI_DEFAULT_REPORT_MS;
    LoraRegion     loraRegion       = LoraRegion::AU915;
    LoraModeConfig loraMode         = LoraModeConfig::AUTO;
    int8_t         loraTxPowerDbm   = KOMPI_LORA_DEFAULT_TX_DBM;
    uint32_t       loraFreqHz       = KOMPI_LORA_FREQ_HZ;
};

struct GpsFix {
    bool     valid       = false;
    double   lat         = 0.0;
    double   lon         = 0.0;
    uint64_t timestampMs = 0;
    uint8_t  sats        = 0;
    bool     altValid    = false;
    double   altM        = 0.0;
};

struct PeerEntry {
    bool      active       = false;
    uint8_t   mac[6]       = {0};
    char      idHex[33]    = {0};
    char      shortSuf[5]  = {0};
    bool      isMaster     = false;
    bool      gpsValid     = false;
    int32_t   latE6        = 0;
    int32_t   lonE6        = 0;
    bool      altValid     = false;
    int16_t   altHalfM     = 0;
    uint8_t   battery      = 0;
    uint32_t  tsSec        = 0;
    uint32_t  lastBleRxMs  = 0;
    uint32_t  lastLoraRxMs = 0;
    uint32_t  lastAnyRxMs  = 0;
    int16_t   lastRssi     = 0;
    bool      hasFw        = false;
    char      fwStr[16]    = {0};
    PeerState state        = PeerState::ACTIVE_BLE;
};

struct RxAction {
    bool           shouldRelay    = false;
    MeshPacket     relayPkt{};
    bool           controlApplied = false;
    LoraModeConfig newLoraMode    = LoraModeConfig::AUTO;
    bool           regionApplied  = false;
    LoraRegion     newLoraRegion  = LoraRegion::AU915;
    bool           powerOffApplied = false;
};

struct EngineTickActions {
    bool       sendBleSelf             = false;
    MeshPacket bleSelfPkt{};
    bool       sendBleNodeInfo         = false;
    MeshPacket bleNodeInfoPkt{};
    bool       slaveLoraFallbackActive = false;
    bool       sendLoraSelf            = false;
    MeshPacket loraSelfPkt{};
    bool       sendLoraNodeInfo        = false;
    MeshPacket loraNodeInfoPkt{};
    bool       masterWantLoraRx        = false;
    bool       sendPhoneSnapshot       = false;
};

struct PeerCounts {
    uint8_t bleActive    = 0;
    uint8_t loraActive   = 0;
    uint8_t missingBle   = 0;
    uint8_t staleOffline = 0;
    uint8_t totalActive  = 0;
};

struct DiagnosticsCounters {
    uint32_t uptimeS         = 0;
    uint32_t freeHeapKb      = 0;
    const char* loraStateStr = "IDLE";
    uint16_t vbatMv          = 0;
    uint8_t  batteryPct      = 0;
    GpsFix   gps{};
    uint32_t gpsBytes        = 0;
    uint32_t gpsCrcErr       = 0;
    uint32_t bleAdv          = 0;
    uint32_t bleTx           = 0;
    uint32_t bleRx           = 0;
    uint32_t bleBad          = 0;
    uint32_t loraTxOk        = 0;
    uint32_t loraTxFail      = 0;
    int16_t  loraLastTxRc    = 0;
    uint32_t loraRxOk        = 0;
    uint32_t loraRxCrc       = 0;
    uint32_t loraRxBad       = 0;
    uint32_t loraDio1        = 0;
    int16_t  loraLastRssi    = 0;
    float    loraLastSnr     = 0.0f;
    uint16_t bleMtu          = 23;
};

class SeenCache {
public:
    void clear();
    bool hasSeen(const uint8_t nodeId[6], uint8_t seq, uint32_t nowMs) const;
    void record(const uint8_t nodeId[6], uint8_t seq, uint32_t nowMs);

private:
    struct Entry {
        bool     valid    = false;
        uint8_t  nodeId[6] = {0};
        uint8_t  seq      = 0;
        uint32_t seenAtMs = 0;
    };
    Entry  entries_[KOMPI_SEEN_CACHE_SIZE];
    size_t cursor_ = 0;
};

class TrackerEngine {
public:
    void init(const uint8_t selfMac[6], const TrackerConfig& cfg, uint32_t nowMs = 0);

    void setConfig(const TrackerConfig& cfg, uint32_t nowMs);
    const TrackerConfig& config() const { return cfg_; }
    const uint8_t* selfMac() const { return selfMac_; }
    const char* selfIdHex() const { return selfIdHex_; }
    const char* selfShortSuffix() const { return selfShortSuffix_; }

    static const char* loraModeString(LoraModeConfig mode);
    static const char* loraRegionString(LoraRegion region);
    static bool        parseLoraRegionString(const char* s, LoraRegion& outRegion);
    static uint32_t    defaultFreqForRegion(LoraRegion region);
    static void        freqBoundsForRegion(LoraRegion region, uint32_t& outMinHz, uint32_t& outMaxHz);
    static bool        isFreqValidForRegion(LoraRegion region, uint32_t freqHz);
    static int8_t      maxTxPowerForRegion(LoraRegion region, uint32_t freqHz);
    static void        sanitizeLoraConfig(TrackerConfig& cfg);

    /// Build a remote-control MeshPacket (e.g. CTRL_CMD_SET_LORA_MODE) and record in SeenCache.
    MeshPacket buildControlPacket(uint8_t cmd, uint8_t arg, uint8_t ttl, uint32_t nowMs);

    /// Process a validated MeshPacket received over BLE Mesh.
    RxAction onRxBlePacket(const MeshPacket& pkt, int16_t rssi, uint32_t nowMs);

    /// Process a validated MeshPacket received over LoRa.
    RxAction onRxLoraPacket(const MeshPacket& pkt, int16_t rssi, float snr, uint32_t nowMs);

    /// Periodic scheduler tick. Pass loraJitterMs=0 in deterministic tests.
    EngineTickActions tick(
        uint32_t nowMs,
        const GpsFix& selfGps,
        uint8_t selfBattery,
        uint32_t loraJitterMs = 0);

    /// Serialize self (when Master) + all non-stale peers into JSON array matching json-format.json.
    void serializeFleetJson(
        std::string& outJson,
        const char* selfFwVersion = KOMPI_FW_VERSION) const;

    /// Serialize compact device status JSON for BLE Device Info characteristic (7a1f0004-...).
    void serializeDeviceInfoJson(
        const char* fwVersion,
        const char* deviceName,
        const DiagnosticsCounters& c,
        std::string& outJson) const;

    /// Serialize rich diagnostics JSON for BLE Diagnostics characteristic (7a1f0005-...).
    void serializeDiagnosticsJson(
        uint32_t nowMs,
        const DiagnosticsCounters& c,
        std::string& outJson,
        const char* fwVersion = KOMPI_FW_VERSION) const;

    PeerCounts peerCounts() const;
    bool isSlaveBleLinked(uint32_t nowMs) const;
    const PeerEntry* peers() const { return peers_; }
    size_t maxPeers() const { return KOMPI_MAX_FLEET_NODES; }

private:
    PeerEntry* findOrAllocPeer(const uint8_t mac[6], uint32_t nowMs);
    MeshPacket buildSelfPacket(bool viaLora, uint8_t ttl, const GpsFix& gps, uint8_t battery);
    MeshPacket buildNodeInfoPacket(bool viaLora, uint8_t ttl, uint8_t battery);

    uint8_t       selfMac_[6]         = {0};
    char          selfIdHex_[33]      = {0};
    char          selfShortSuffix_[5] = {0};
    TrackerConfig cfg_{};

    SeenCache seenCache_;
    PeerEntry peers_[KOMPI_MAX_FLEET_NODES];

    GpsFix   lastSelfGps_{};
    uint8_t  lastSelfBattery_ = 0;

    uint8_t  txSeq_               = 0;
    uint32_t bootMs_              = 0;
    bool     initialized_         = false;
    bool     hasHeardMaster_      = false;
    uint32_t lastMasterBleSeenMs_ = 0;

    uint32_t nextBleReportMs_     = 0;
    uint32_t nextLoraTxMs_        = 0;
    uint32_t nextPhoneSnapMs_     = 0;
    uint32_t nextNodeInfoMs_      = 0;
    bool     slaveLoraActive_     = false;
};

}  // namespace kompi
