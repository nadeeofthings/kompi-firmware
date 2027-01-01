#include "tracker_engine.h"

#include <cctype>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace kompi {

namespace {

int32_t degToE6(double deg) {
    return static_cast<int32_t>(std::llround(deg * 1e6));
}

double e6ToDeg(int32_t e6) {
    return static_cast<double>(e6) / 1e6;
}

void appendJsonNodeEntry(
    std::string& out,
    const char* idHex,
    const char* fwVersion,
    double lat,
    double lon,
    bool altValid,
    double altM,
    uint8_t battery,
    uint64_t timestampMs) {
    char altJson[24];
    if (altValid) {
        std::snprintf(altJson, sizeof(altJson), "\"alt\":%.1f", altM);
    } else {
        std::snprintf(altJson, sizeof(altJson), "\"alt\":null");
    }

    char buf[272];
    int n = 0;
    if (fwVersion && fwVersion[0] != '\0') {
        n = std::snprintf(
            buf,
            sizeof(buf),
            "{\"v\":1,\"fw\":\"%s\",\"id\":\"%s\",\"lat\":%.6f,\"lon\":%.6f,%s,\"battery\":%u,\"timestamp\":%" PRIu64 "}",
            fwVersion,
            idHex,
            lat,
            lon,
            altJson,
            static_cast<unsigned>(battery),
            timestampMs);
    } else {
        n = std::snprintf(
            buf,
            sizeof(buf),
            "{\"v\":1,\"fw\":null,\"id\":\"%s\",\"lat\":%.6f,\"lon\":%.6f,%s,\"battery\":%u,\"timestamp\":%" PRIu64 "}",
            idHex,
            lat,
            lon,
            altJson,
            static_cast<unsigned>(battery),
            timestampMs);
    }
    if (n > 0) {
        out.append(buf, static_cast<size_t>(n));
    }
}

const char* peerStateStr(PeerState st) {
    switch (st) {
        case PeerState::ACTIVE_BLE:    return "BLE";
        case PeerState::MISSING_BLE:   return "MISSING";
        case PeerState::ACTIVE_LORA:   return "LORA";
        case PeerState::STALE_OFFLINE:
        default:                       return "OFFLINE";
    }
}

void applyNodeInfoToPeer(
    PeerEntry* p,
    const MeshPacket& pkt,
    int16_t rssi,
    bool directLoraRx,
    uint32_t nowMs) {
    if (!p) return;
    uint8_t maj = 0, min = 0, pat = 0, hwRev = 0;
    unpackFirmwareVersion(static_cast<uint32_t>(pkt.lat_e6), maj, min, pat, hwRev);
    (void)hwRev;
    formatFirmwareVersion(maj, min, pat, p->fwStr);
    p->hasFw = true;
    p->isMaster = pkt.isMaster();
    p->battery = pkt.battery;
    p->lastRssi = rssi;
    p->lastAnyRxMs = nowMs;
    if (directLoraRx || pkt.isViaLora()) {
        p->lastLoraRxMs = nowMs;
        bool recentDirectBle = !directLoraRx &&
                               (p->lastBleRxMs > 0) &&
                               ((nowMs - p->lastBleRxMs) <= KOMPI_MASTER_SLAVE_MISSING_MS);
        if (!recentDirectBle || p->state != PeerState::ACTIVE_BLE) {
            p->state = PeerState::ACTIVE_LORA;
        }
    } else {
        p->lastBleRxMs = nowMs;
        p->state = PeerState::ACTIVE_BLE;
    }
}

}  // namespace

const char* TrackerEngine::loraModeString(LoraModeConfig mode) {
    switch (mode) {
        case LoraModeConfig::FORCE_ON:  return "FORCE_ON";
        case LoraModeConfig::LORA_ONLY: return "LORA_ONLY";
        case LoraModeConfig::AUTO:
        default:                        return "AUTO";
    }
}

const char* TrackerEngine::loraRegionString(LoraRegion region) {
    switch (region) {
        case LoraRegion::EU868: return "EU868";
        case LoraRegion::US915: return "US915";
        case LoraRegion::AU915:
        default:                return "AU915";
    }
}

bool TrackerEngine::parseLoraRegionString(const char* s, LoraRegion& outRegion) {
    if (!s || s[0] == '\0') return false;
    char upper[16];
    size_t i = 0;
    for (; s[i] != '\0' && i + 1 < sizeof(upper); ++i) {
        upper[i] = static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    }
    upper[i] = '\0';
    if (s[i] != '\0') return false;

    if (std::strcmp(upper, "AU915") == 0) {
        outRegion = LoraRegion::AU915;
        return true;
    }
    if (std::strcmp(upper, "EU868") == 0) {
        outRegion = LoraRegion::EU868;
        return true;
    }
    if (std::strcmp(upper, "US915") == 0) {
        outRegion = LoraRegion::US915;
        return true;
    }
    return false;
}

uint32_t TrackerEngine::defaultFreqForRegion(LoraRegion region) {
    switch (region) {
        case LoraRegion::EU868: return KOMPI_LORA_EU868_DEFAULT_HZ;
        case LoraRegion::US915: return KOMPI_LORA_US915_DEFAULT_HZ;
        case LoraRegion::AU915:
        default:                return KOMPI_LORA_AU915_DEFAULT_HZ;
    }
}

void TrackerEngine::freqBoundsForRegion(LoraRegion region, uint32_t& outMinHz, uint32_t& outMaxHz) {
    switch (region) {
        case LoraRegion::EU868:
            outMinHz = KOMPI_LORA_EU868_MIN_HZ;
            outMaxHz = KOMPI_LORA_EU868_MAX_HZ;
            break;
        case LoraRegion::US915:
            outMinHz = KOMPI_LORA_US915_MIN_HZ;
            outMaxHz = KOMPI_LORA_US915_MAX_HZ;
            break;
        case LoraRegion::AU915:
        default:
            outMinHz = KOMPI_LORA_AU915_MIN_HZ;
            outMaxHz = KOMPI_LORA_AU915_MAX_HZ;
            break;
    }
}

bool TrackerEngine::isFreqValidForRegion(LoraRegion region, uint32_t freqHz) {
    uint32_t minHz = 0, maxHz = 0;
    freqBoundsForRegion(region, minHz, maxHz);
    return (freqHz >= minHz) && (freqHz <= maxHz);
}

int8_t TrackerEngine::maxTxPowerForRegion(LoraRegion region, uint32_t freqHz) {
    if (region == LoraRegion::EU868) {
        if (freqHz >= KOMPI_LORA_EU868_HP_MIN_HZ && freqHz <= KOMPI_LORA_EU868_HP_MAX_HZ) {
            return KOMPI_LORA_MAX_TX_DBM;
        }
        return KOMPI_LORA_EU868_STD_MAX_TX_DBM;
    }
    return KOMPI_LORA_MAX_TX_DBM;
}

void TrackerEngine::sanitizeLoraConfig(TrackerConfig& cfg) {
    if (static_cast<uint8_t>(cfg.loraRegion) > static_cast<uint8_t>(LoraRegion::US915)) {
        cfg.loraRegion = LoraRegion::AU915;
    }
    if (!isFreqValidForRegion(cfg.loraRegion, cfg.loraFreqHz)) {
        cfg.loraFreqHz = defaultFreqForRegion(cfg.loraRegion);
    }
    int8_t maxTx = maxTxPowerForRegion(cfg.loraRegion, cfg.loraFreqHz);
    if (cfg.loraTxPowerDbm < KOMPI_LORA_MIN_TX_DBM) cfg.loraTxPowerDbm = KOMPI_LORA_MIN_TX_DBM;
    if (cfg.loraTxPowerDbm > maxTx) cfg.loraTxPowerDbm = maxTx;
}

void SeenCache::clear() {
    for (size_t i = 0; i < KOMPI_SEEN_CACHE_SIZE; ++i) {
        entries_[i] = Entry{};
    }
    cursor_ = 0;
}

bool SeenCache::hasSeen(const uint8_t nodeId[6], uint8_t seq, uint32_t nowMs) const {
    for (size_t i = 0; i < KOMPI_SEEN_CACHE_SIZE; ++i) {
        const Entry& e = entries_[i];
        if (!e.valid) continue;
        if (e.seq == seq && std::memcmp(e.nodeId, nodeId, 6) == 0) {
            if ((nowMs - e.seenAtMs) < KOMPI_SEEN_CACHE_EXPIRY_MS) {
                return true;
            }
        }
    }
    return false;
}

void SeenCache::record(const uint8_t nodeId[6], uint8_t seq, uint32_t nowMs) {
    for (size_t i = 0; i < KOMPI_SEEN_CACHE_SIZE; ++i) {
        Entry& e = entries_[i];
        if (e.valid && e.seq == seq && std::memcmp(e.nodeId, nodeId, 6) == 0) {
            e.seenAtMs = nowMs;
            return;
        }
    }
    Entry& slot = entries_[cursor_];
    slot.valid = true;
    std::memcpy(slot.nodeId, nodeId, 6);
    slot.seq = seq;
    slot.seenAtMs = nowMs;
    cursor_ = (cursor_ + 1) % KOMPI_SEEN_CACHE_SIZE;
}

void TrackerEngine::init(const uint8_t selfMac[6], const TrackerConfig& cfg, uint32_t nowMs) {
    std::memcpy(selfMac_, selfMac, 6);
    macToDeviceIdHex(selfMac_, selfIdHex_);
    macToShortSuffix(selfMac_, selfShortSuffix_);
    cfg_ = cfg;
    sanitizeLoraConfig(cfg_);

    seenCache_.clear();
    for (size_t i = 0; i < KOMPI_MAX_FLEET_NODES; ++i) {
        peers_[i] = PeerEntry{};
    }

    lastSelfGps_ = GpsFix{};
    lastSelfBattery_ = 0;
    txSeq_ = 0;
    bootMs_ = nowMs;
    initialized_ = true;
    hasHeardMaster_ = false;
    lastMasterBleSeenMs_ = nowMs;
    nextBleReportMs_ = nowMs;
    nextLoraTxMs_ = nowMs;
    nextPhoneSnapMs_ = nowMs + cfg_.reportIntervalMs;
    nextNodeInfoMs_ = nowMs + 1500UL;
    slaveLoraActive_ = false;
}

void TrackerEngine::setConfig(const TrackerConfig& cfg, uint32_t nowMs) {
    bool netChanged = (cfg.netId != cfg_.netId);
    bool roleChanged = (cfg.role != cfg_.role);
    bool modeChanged = (cfg.loraMode != cfg_.loraMode);
    cfg_ = cfg;
    sanitizeLoraConfig(cfg_);
    if (netChanged) {
        seenCache_.clear();
        for (size_t i = 0; i < KOMPI_MAX_FLEET_NODES; ++i) {
            peers_[i] = PeerEntry{};
        }
    }
    if (roleChanged) {
        hasHeardMaster_ = false;
        lastMasterBleSeenMs_ = nowMs;
        bootMs_ = nowMs;
        slaveLoraActive_ = false;
        nextBleReportMs_ = nowMs;
        nextLoraTxMs_ = nowMs;
        nextPhoneSnapMs_ = nowMs;
        nextNodeInfoMs_ = nowMs + 500UL;
    } else if (modeChanged) {
        if (cfg_.loraMode == LoraModeConfig::FORCE_ON || cfg_.loraMode == LoraModeConfig::LORA_ONLY) {
            nextLoraTxMs_ = nowMs;
        }
    }
}

PeerEntry* TrackerEngine::findOrAllocPeer(const uint8_t mac[6], uint32_t nowMs) {
    (void)nowMs;
    int freeIdx = -1;
    int oldestStaleIdx = -1;
    int oldestAnyIdx = 0;
    uint32_t oldestStaleMs = UINT32_MAX;
    uint32_t oldestAnyMs = UINT32_MAX;

    for (size_t i = 0; i < KOMPI_MAX_FLEET_NODES; ++i) {
        if (peers_[i].active) {
            if (std::memcmp(peers_[i].mac, mac, 6) == 0) {
                return &peers_[i];
            }
            if (peers_[i].state == PeerState::STALE_OFFLINE && peers_[i].lastAnyRxMs < oldestStaleMs) {
                oldestStaleMs = peers_[i].lastAnyRxMs;
                oldestStaleIdx = static_cast<int>(i);
            }
            if (peers_[i].lastAnyRxMs < oldestAnyMs) {
                oldestAnyMs = peers_[i].lastAnyRxMs;
                oldestAnyIdx = static_cast<int>(i);
            }
        } else if (freeIdx < 0) {
            freeIdx = static_cast<int>(i);
        }
    }

    int targetIdx = (freeIdx >= 0) ? freeIdx : ((oldestStaleIdx >= 0) ? oldestStaleIdx : oldestAnyIdx);
    PeerEntry& entry = peers_[targetIdx];
    entry = PeerEntry{};
    entry.active = true;
    std::memcpy(entry.mac, mac, 6);
    macToDeviceIdHex(mac, entry.idHex);
    macToShortSuffix(mac, entry.shortSuf);
    return &entry;
}

MeshPacket TrackerEngine::buildSelfPacket(bool viaLora, uint8_t ttl, const GpsFix& gps, uint8_t battery) {
    MeshPacket pkt{};
    bool isMaster = (cfg_.role == DeviceRole::MASTER);
    pkt.magic_ver = isMaster ? PKT_MAGIC_MASTER_BEACON : PKT_MAGIC_TELEMETRY;
    pkt.setTtl(ttl);
    pkt.setFlags(isMaster, gps.valid, viaLora, gps.altValid);
    pkt.seq = ++txSeq_;
    std::memcpy(pkt.node_id, selfMac_, 6);
    pkt.lat_e6 = gps.valid ? degToE6(gps.lat) : 0;
    pkt.lon_e6 = gps.valid ? degToE6(gps.lon) : 0;
    pkt.alt_half_m = gps.altValid ? altitudeMetersToHalfMeters(gps.altM) : 0;
    pkt.battery = (battery > 100) ? 100 : battery;
    pkt.ts_sec = static_cast<uint32_t>(gps.timestampMs / 1000ULL);
    pkt.net_id = cfg_.netId;
    pkt.crc16 = 0;
    return pkt;
}

MeshPacket TrackerEngine::buildNodeInfoPacket(bool viaLora, uint8_t ttl, uint8_t battery) {
    MeshPacket pkt{};
    pkt.magic_ver = PKT_MAGIC_NODE_INFO;
    pkt.setTtl(ttl);
    pkt.setFlags(cfg_.role == DeviceRole::MASTER, false, viaLora);
    pkt.seq = ++txSeq_;
    std::memcpy(pkt.node_id, selfMac_, 6);
    pkt.lat_e6 = static_cast<int32_t>(
        packFirmwareVersion(KOMPI_FW_MAJOR, KOMPI_FW_MINOR, KOMPI_FW_PATCH, KOMPI_HW_REV));
    pkt.lon_e6 = 0;
    pkt.alt_half_m = 0;
    pkt.battery = (battery > 100) ? 100 : battery;
    pkt.ts_sec = 0;
    pkt.net_id = cfg_.netId;
    pkt.crc16 = 0;
    return pkt;
}

MeshPacket TrackerEngine::buildControlPacket(uint8_t cmd, uint8_t arg, uint8_t ttl, uint32_t nowMs) {
    MeshPacket pkt{};
    pkt.magic_ver = PKT_MAGIC_CONTROL;
    pkt.setTtl(ttl);
    pkt.setFlags(cfg_.role == DeviceRole::MASTER, false, false);
    pkt.seq = ++txSeq_;
    std::memcpy(pkt.node_id, selfMac_, 6);
    pkt.lat_e6 = static_cast<int32_t>((static_cast<uint32_t>(arg) << 8) | cmd);
    pkt.lon_e6 = 0;
    pkt.alt_half_m = 0;
    pkt.battery = 0;
    pkt.ts_sec = 0;
    pkt.net_id = cfg_.netId;
    pkt.crc16 = 0;
    seenCache_.record(selfMac_, pkt.seq, nowMs);
    return pkt;
}

RxAction TrackerEngine::onRxBlePacket(const MeshPacket& pkt, int16_t rssi, uint32_t nowMs) {
    RxAction action{};
    if (!initialized_) return action;
    if (pkt.net_id != cfg_.netId) return action;
    if (std::memcmp(pkt.node_id, selfMac_, 6) == 0) return action;
    if (seenCache_.hasSeen(pkt.node_id, pkt.seq, nowMs)) return action;

    seenCache_.record(pkt.node_id, pkt.seq, nowMs);

    if (pkt.magic_ver == PKT_MAGIC_CONTROL) {
        uint8_t cmd = static_cast<uint8_t>(static_cast<uint32_t>(pkt.lat_e6) & 0xFFU);
        uint8_t arg = static_cast<uint8_t>((static_cast<uint32_t>(pkt.lat_e6) >> 8) & 0xFFU);
        if (cmd == CTRL_CMD_SET_LORA_MODE && arg <= static_cast<uint8_t>(LoraModeConfig::LORA_ONLY)) {
            cfg_.loraMode = static_cast<LoraModeConfig>(arg);
            if (cfg_.loraMode == LoraModeConfig::FORCE_ON || cfg_.loraMode == LoraModeConfig::LORA_ONLY) {
                nextLoraTxMs_ = nowMs;
            }
            action.controlApplied = true;
            action.newLoraMode = cfg_.loraMode;
        } else if (cmd == CTRL_CMD_SET_LORA_REGION && arg <= static_cast<uint8_t>(LoraRegion::US915)) {
            cfg_.loraRegion = static_cast<LoraRegion>(arg);
            cfg_.loraFreqHz = defaultFreqForRegion(cfg_.loraRegion);
            sanitizeLoraConfig(cfg_);
            action.regionApplied = true;
            action.newLoraRegion = cfg_.loraRegion;
        } else if (cmd == CTRL_CMD_POWER_OFF) {
            action.powerOffApplied = true;
        }
        if (pkt.ttl() > 0) {
            action.shouldRelay = true;
            action.relayPkt = pkt;
            action.relayPkt.setTtl(static_cast<uint8_t>(pkt.ttl() - 1));
        }
        return action;
    }

    // Master beacons (over BLE, not relayed LoRa) prove this node is in BLE mesh range of a Master.
    if (pkt.isMaster() && !pkt.isViaLora()) {
        hasHeardMaster_ = true;
        lastMasterBleSeenMs_ = nowMs;
        if (cfg_.role == DeviceRole::SLAVE &&
            cfg_.loraMode == LoraModeConfig::AUTO &&
            slaveLoraActive_) {
            slaveLoraActive_ = false;
        }
    }

    if (pkt.magic_ver == PKT_MAGIC_NODE_INFO) {
        if (cfg_.role == DeviceRole::MASTER) {
            bool ignoreForLoraOnly = (cfg_.loraMode == LoraModeConfig::LORA_ONLY) &&
                                     !pkt.isMaster() && !pkt.isViaLora();
            if (!ignoreForLoraOnly) {
                PeerEntry* p = findOrAllocPeer(pkt.node_id, nowMs);
                applyNodeInfoToPeer(p, pkt, rssi, false, nowMs);
            }
        }
        if (pkt.ttl() > 0) {
            action.shouldRelay = true;
            action.relayPkt = pkt;
            action.relayPkt.setTtl(static_cast<uint8_t>(pkt.ttl() - 1));
        }
        return action;
    }

    if (cfg_.role == DeviceRole::MASTER) {
        // In LORA_ONLY test mode, ignore direct Slave BLE telemetry so fleet table proves LoRa RX works.
        bool ignoreForLoraOnly = (cfg_.loraMode == LoraModeConfig::LORA_ONLY) &&
                                 !pkt.isMaster() && !pkt.isViaLora();
        if (!ignoreForLoraOnly) {
            PeerEntry* p = findOrAllocPeer(pkt.node_id, nowMs);
            p->isMaster = pkt.isMaster();
            p->gpsValid = pkt.isGpsValid();
            if (pkt.isGpsValid() || !p->gpsValid) {
                p->latE6 = pkt.lat_e6;
                p->lonE6 = pkt.lon_e6;
            }
            if (pkt.isAltValid() || !p->altValid) {
                p->altValid = pkt.isAltValid();
                p->altHalfM = pkt.alt_half_m;
            }
            p->battery = pkt.battery;
            if (pkt.ts_sec > 0 || p->tsSec == 0) {
                p->tsSec = pkt.ts_sec;
            }
            p->lastRssi = rssi;
            p->lastAnyRxMs = nowMs;
            if (pkt.isViaLora()) {
                p->lastLoraRxMs = nowMs;
                bool recentDirectBle = (p->lastBleRxMs > 0) &&
                                       ((nowMs - p->lastBleRxMs) <= KOMPI_MASTER_SLAVE_MISSING_MS);
                if (!recentDirectBle || p->state != PeerState::ACTIVE_BLE) {
                    p->state = PeerState::ACTIVE_LORA;
                }
            } else {
                p->lastBleRxMs = nowMs;
                p->state = PeerState::ACTIVE_BLE;
            }
        }
    }

    if (pkt.ttl() > 0) {
        action.shouldRelay = true;
        action.relayPkt = pkt;
        action.relayPkt.setTtl(static_cast<uint8_t>(pkt.ttl() - 1));
    }
    return action;
}

RxAction TrackerEngine::onRxLoraPacket(const MeshPacket& pkt, int16_t rssi, float snr, uint32_t nowMs) {
    (void)snr;
    RxAction action{};
    if (!initialized_) return action;
    if (pkt.net_id != cfg_.netId) return action;
    if (std::memcmp(pkt.node_id, selfMac_, 6) == 0) return action;

    if (pkt.magic_ver == PKT_MAGIC_CONTROL) {
        if (!seenCache_.hasSeen(pkt.node_id, pkt.seq, nowMs)) {
            seenCache_.record(pkt.node_id, pkt.seq, nowMs);
            uint8_t cmd = static_cast<uint8_t>(static_cast<uint32_t>(pkt.lat_e6) & 0xFFU);
            uint8_t arg = static_cast<uint8_t>((static_cast<uint32_t>(pkt.lat_e6) >> 8) & 0xFFU);
            if (cmd == CTRL_CMD_SET_LORA_MODE && arg <= static_cast<uint8_t>(LoraModeConfig::LORA_ONLY)) {
                cfg_.loraMode = static_cast<LoraModeConfig>(arg);
                if (cfg_.loraMode == LoraModeConfig::FORCE_ON || cfg_.loraMode == LoraModeConfig::LORA_ONLY) {
                    nextLoraTxMs_ = nowMs;
                }
                action.controlApplied = true;
                action.newLoraMode = cfg_.loraMode;
            } else if (cmd == CTRL_CMD_SET_LORA_REGION && arg <= static_cast<uint8_t>(LoraRegion::US915)) {
                cfg_.loraRegion = static_cast<LoraRegion>(arg);
                cfg_.loraFreqHz = defaultFreqForRegion(cfg_.loraRegion);
                sanitizeLoraConfig(cfg_);
                action.regionApplied = true;
                action.newLoraRegion = cfg_.loraRegion;
            } else if (cmd == CTRL_CMD_POWER_OFF) {
                action.powerOffApplied = true;
            }
            if (pkt.ttl() > 0) {
                action.shouldRelay = true;
                action.relayPkt = pkt;
                action.relayPkt.setTtl(static_cast<uint8_t>(pkt.ttl() - 1));
            }
        }
        return action;
    }

    if (cfg_.role != DeviceRole::MASTER) return action;

    bool alreadySeen = seenCache_.hasSeen(pkt.node_id, pkt.seq, nowMs);
    seenCache_.record(pkt.node_id, pkt.seq, nowMs);

    if (pkt.magic_ver == PKT_MAGIC_NODE_INFO) {
        PeerEntry* p = findOrAllocPeer(pkt.node_id, nowMs);
        applyNodeInfoToPeer(p, pkt, rssi, true, nowMs);
        if (!alreadySeen) {
            action.shouldRelay = true;
            action.relayPkt = pkt;
            action.relayPkt.setFlags(pkt.isMaster(), false, true);
            action.relayPkt.setTtl(KOMPI_MESH_RELAY_TTL_LORA);
        }
        return action;
    }

    PeerEntry* p = findOrAllocPeer(pkt.node_id, nowMs);
    p->isMaster = pkt.isMaster();
    p->gpsValid = pkt.isGpsValid();
    if (pkt.isGpsValid() || !p->gpsValid) {
        p->latE6 = pkt.lat_e6;
        p->lonE6 = pkt.lon_e6;
    }
    if (pkt.isAltValid() || !p->altValid) {
        p->altValid = pkt.isAltValid();
        p->altHalfM = pkt.alt_half_m;
    }
    p->battery = pkt.battery;
    if (pkt.ts_sec > 0 || p->tsSec == 0) {
        p->tsSec = pkt.ts_sec;
    }
    p->lastRssi = rssi;
    p->lastLoraRxMs = nowMs;
    p->lastAnyRxMs = nowMs;
    p->state = PeerState::ACTIVE_LORA;

    if (!alreadySeen) {
        action.shouldRelay = true;
        action.relayPkt = pkt;
        action.relayPkt.setFlags(pkt.isMaster(), pkt.isGpsValid(), true, pkt.isAltValid());
        action.relayPkt.setTtl(KOMPI_MESH_RELAY_TTL_LORA);
    }
    return action;
}

EngineTickActions TrackerEngine::tick(
    uint32_t nowMs,
    const GpsFix& selfGps,
    uint8_t selfBattery,
    uint32_t loraJitterMs) {
    EngineTickActions out{};
    if (!initialized_) return out;

    lastSelfGps_ = selfGps;
    lastSelfBattery_ = (selfBattery > 100) ? 100 : selfBattery;

    // 1. Periodic BLE self telemetry / Master beacon (muted for Slaves in LORA_ONLY test mode)
    bool allowBleSelf = !(cfg_.role == DeviceRole::SLAVE && cfg_.loraMode == LoraModeConfig::LORA_ONLY);
    if (static_cast<int32_t>(nowMs - nextBleReportMs_) >= 0) {
        nextBleReportMs_ = nowMs + cfg_.reportIntervalMs;
        if (allowBleSelf) {
            out.sendBleSelf = true;
            out.bleSelfPkt = buildSelfPacket(false, KOMPI_MESH_MAX_TTL, selfGps, lastSelfBattery_);
            seenCache_.record(selfMac_, out.bleSelfPkt.seq, nowMs);
        }
    }

    // 2. Role-specific LoRa / fleet state
    if (cfg_.role == DeviceRole::SLAVE) {
        bool forceLora = (cfg_.loraMode == LoraModeConfig::FORCE_ON ||
                          cfg_.loraMode == LoraModeConfig::LORA_ONLY);
        bool bleLost = false;
        if (forceLora) {
            bleLost = true;
        } else if (hasHeardMaster_) {
            bleLost = (nowMs - lastMasterBleSeenMs_) > KOMPI_SLAVE_BLE_LOST_MS;
        } else {
            bleLost = (nowMs - bootMs_) > KOMPI_SLAVE_BLE_LOST_MS;
        }

        if (bleLost) {
            if (!slaveLoraActive_) {
                slaveLoraActive_ = true;
                nextLoraTxMs_ = nowMs;
            }
            if (static_cast<int32_t>(nowMs - nextLoraTxMs_) >= 0) {
                uint32_t interval = (cfg_.loraMode == LoraModeConfig::LORA_ONLY)
                                        ? KOMPI_LORA_ONLY_TX_INTERVAL_MS
                                        : KOMPI_LORA_TX_INTERVAL_MS;
                nextLoraTxMs_ = nowMs + interval + loraJitterMs;
                out.sendLoraSelf = true;
                out.loraSelfPkt = buildSelfPacket(true, 0, selfGps, lastSelfBattery_);
            }
        } else {
            slaveLoraActive_ = false;
        }
        out.slaveLoraFallbackActive = slaveLoraActive_;
        out.masterWantLoraRx = false;
        out.sendPhoneSnapshot = false;
    } else {
        // Master peer state maintenance & LoRa RX demand
        slaveLoraActive_ = false;
        bool anyMissingOrLora = false;

        for (size_t i = 0; i < KOMPI_MAX_FLEET_NODES; ++i) {
            PeerEntry& p = peers_[i];
            if (!p.active) continue;

            if ((nowMs - p.lastAnyRxMs) > KOMPI_MASTER_PEER_OFFLINE_MS) {
                p.state = PeerState::STALE_OFFLINE;
                continue;
            }

            if (p.state == PeerState::ACTIVE_LORA) {
                if ((nowMs - p.lastLoraRxMs) > KOMPI_MASTER_SLAVE_MISSING_MS) {
                    if (p.lastBleRxMs == 0 || (nowMs - p.lastBleRxMs) > KOMPI_MASTER_SLAVE_MISSING_MS) {
                        p.state = PeerState::MISSING_BLE;
                    } else {
                        p.state = PeerState::ACTIVE_BLE;
                    }
                }
            } else if (p.state == PeerState::ACTIVE_BLE) {
                if (!p.isMaster && (nowMs - p.lastBleRxMs) > KOMPI_MASTER_SLAVE_MISSING_MS) {
                    p.state = PeerState::MISSING_BLE;
                }
            }

            if (!p.isMaster && (p.state == PeerState::MISSING_BLE || p.state == PeerState::ACTIVE_LORA)) {
                anyMissingOrLora = true;
            }
        }

        bool masterForce = (cfg_.loraMode == LoraModeConfig::FORCE_ON ||
                            cfg_.loraMode == LoraModeConfig::LORA_ONLY);
        out.masterWantLoraRx = masterForce || anyMissingOrLora;

        if (static_cast<int32_t>(nowMs - nextPhoneSnapMs_) >= 0) {
            nextPhoneSnapMs_ = nowMs + cfg_.reportIntervalMs;
            out.sendPhoneSnapshot = true;
        }
    }

    // 3. Periodic node-info broadcast (carries firmware version over BLE + LoRa)
    if (static_cast<int32_t>(nowMs - nextNodeInfoMs_) >= 0) {
        if (out.sendLoraSelf && cfg_.role == DeviceRole::SLAVE && slaveLoraActive_) {
            // Avoid two back-to-back LoRa TX requests on the same tick
            nextNodeInfoMs_ = nowMs + 2500UL;
        } else {
            nextNodeInfoMs_ = nowMs + KOMPI_NODE_INFO_INTERVAL_MS;
            if (allowBleSelf) {
                out.sendBleNodeInfo = true;
                out.bleNodeInfoPkt = buildNodeInfoPacket(false, KOMPI_MESH_MAX_TTL, lastSelfBattery_);
                seenCache_.record(selfMac_, out.bleNodeInfoPkt.seq, nowMs);
            }
            if (cfg_.role == DeviceRole::SLAVE && slaveLoraActive_) {
                out.sendLoraNodeInfo = true;
                out.loraNodeInfoPkt = buildNodeInfoPacket(true, 0, lastSelfBattery_);
                seenCache_.record(selfMac_, out.loraNodeInfoPkt.seq, nowMs);
            }
        }
    }

    return out;
}

void TrackerEngine::serializeFleetJson(
    std::string& outJson,
    const char* selfFwVersion) const {
    outJson.clear();
    outJson.push_back('[');

    bool first = true;
    if (cfg_.role == DeviceRole::MASTER) {
        appendJsonNodeEntry(
            outJson,
            selfIdHex_,
            (selfFwVersion && selfFwVersion[0] != '\0') ? selfFwVersion : KOMPI_FW_VERSION,
            lastSelfGps_.valid ? lastSelfGps_.lat : 0.0,
            lastSelfGps_.valid ? lastSelfGps_.lon : 0.0,
            lastSelfGps_.altValid,
            lastSelfGps_.altValid ? lastSelfGps_.altM : 0.0,
            lastSelfBattery_,
            lastSelfGps_.timestampMs);
        first = false;
    }

    for (size_t i = 0; i < KOMPI_MAX_FLEET_NODES; ++i) {
        const PeerEntry& p = peers_[i];
        if (!p.active || p.state == PeerState::STALE_OFFLINE) {
            continue;
        }
        if (!first) {
            outJson.push_back(',');
        }
        appendJsonNodeEntry(
            outJson,
            p.idHex,
            p.hasFw ? p.fwStr : nullptr,
            p.gpsValid ? e6ToDeg(p.latE6) : 0.0,
            p.gpsValid ? e6ToDeg(p.lonE6) : 0.0,
            p.altValid,
            p.altValid ? halfMetersToAltitudeMeters(p.altHalfM) : 0.0,
            p.battery,
            static_cast<uint64_t>(p.tsSec) * 1000ULL);
        first = false;
    }

    outJson.push_back(']');
}

void TrackerEngine::serializeDeviceInfoJson(
    const char* fwVersion,
    const char* deviceName,
    const DiagnosticsCounters& c,
    std::string& outJson) const {
    PeerCounts counts = peerCounts();
    char altJson[24];
    if (c.gps.altValid) {
        std::snprintf(altJson, sizeof(altJson), "\"alt\":%.1f", c.gps.altM);
    } else {
        std::snprintf(altJson, sizeof(altJson), "\"alt\":null");
    }

    char buf[736];
    int n = std::snprintf(
        buf,
        sizeof(buf),
        "{\"v\":1,\"id\":\"%s\",\"name\":\"%s\",\"role\":\"%s\",\"fw\":\"%s\",\"board\":\"%s\",\"mtu\":%u,"
        "\"battery\":%u,\"vbat_mv\":%u,\"gps_fix\":%s,\"sats\":%u,%s,\"gps_bytes\":%lu,"
        "\"lora_region\":\"%s\",\"lora_freq_hz\":%lu,"
        "\"lora_mode\":\"%s\",\"lora_state\":\"%s\",\"lora_tx_ok\":%lu,\"lora_tx_fail\":%lu,"
        "\"lora_rx_ok\":%lu,\"lora_rx_crc\":%lu,\"lora_rssi\":%d,\"lora_snr\":%.1f,"
        "\"ble_tx\":%lu,\"ble_rx\":%lu,\"ble_peers\":%u,\"lora_peers\":%u,\"missing_peers\":%u}",
        selfIdHex_,
        deviceName ? deviceName : "",
        (cfg_.role == DeviceRole::MASTER) ? "MASTER" : "SLAVE",
        fwVersion ? fwVersion : "",
        KOMPI_BOARD_ID,
        static_cast<unsigned>(c.bleMtu),
        static_cast<unsigned>(c.batteryPct),
        static_cast<unsigned>(c.vbatMv),
        c.gps.valid ? "true" : "false",
        static_cast<unsigned>(c.gps.sats),
        altJson,
        static_cast<unsigned long>(c.gpsBytes),
        loraRegionString(cfg_.loraRegion),
        static_cast<unsigned long>(cfg_.loraFreqHz),
        loraModeString(cfg_.loraMode),
        c.loraStateStr ? c.loraStateStr : "IDLE",
        static_cast<unsigned long>(c.loraTxOk),
        static_cast<unsigned long>(c.loraTxFail),
        static_cast<unsigned long>(c.loraRxOk),
        static_cast<unsigned long>(c.loraRxCrc),
        static_cast<int>(c.loraLastRssi),
        c.loraLastSnr,
        static_cast<unsigned long>(c.bleTx),
        static_cast<unsigned long>(c.bleRx),
        static_cast<unsigned>(counts.bleActive),
        static_cast<unsigned>(counts.loraActive),
        static_cast<unsigned>(counts.missingBle));
    outJson.assign(buf, (n > 0) ? static_cast<size_t>(n) : 0);
}

void TrackerEngine::serializeDiagnosticsJson(
    uint32_t nowMs,
    const DiagnosticsCounters& c,
    std::string& outJson,
    const char* fwVersion) const {
    outJson.clear();
    char selfAltJson[24];
    if (c.gps.altValid) {
        std::snprintf(selfAltJson, sizeof(selfAltJson), "\"alt\":%.1f", c.gps.altM);
    } else {
        std::snprintf(selfAltJson, sizeof(selfAltJson), "\"alt\":null");
    }

    char head[672];
    int hn = std::snprintf(
        head,
        sizeof(head),
        "{\"v\":1,\"fw\":\"%s\",\"uptime_s\":%lu,\"heap_kb\":%lu,\"role\":\"%s\","
        "\"lora_region\":\"%s\",\"lora_freq_hz\":%lu,\"lora_mode\":\"%s\","
        "\"lora_state\":\"%s\",\"gps\":{\"bytes\":%lu,\"fix\":%s,\"sats\":%u,%s,\"crc_err\":%lu},"
        "\"ble\":{\"adv\":%lu,\"tx\":%lu,\"rx\":%lu,\"bad\":%lu},"
        "\"lora\":{\"tx_ok\":%lu,\"tx_fail\":%lu,\"last_tx_rc\":%d,\"rx_ok\":%lu,"
        "\"rx_crc\":%lu,\"rx_bad\":%lu,\"dio1\":%lu,\"rssi\":%d,\"snr\":%.1f},\"peers\":[",
        (fwVersion && fwVersion[0] != '\0') ? fwVersion : KOMPI_FW_VERSION,
        static_cast<unsigned long>(c.uptimeS),
        static_cast<unsigned long>(c.freeHeapKb),
        (cfg_.role == DeviceRole::MASTER) ? "MASTER" : "SLAVE",
        loraRegionString(cfg_.loraRegion),
        static_cast<unsigned long>(cfg_.loraFreqHz),
        loraModeString(cfg_.loraMode),
        c.loraStateStr ? c.loraStateStr : "IDLE",
        static_cast<unsigned long>(c.gpsBytes),
        c.gps.valid ? "true" : "false",
        static_cast<unsigned>(c.gps.sats),
        selfAltJson,
        static_cast<unsigned long>(c.gpsCrcErr),
        static_cast<unsigned long>(c.bleAdv),
        static_cast<unsigned long>(c.bleTx),
        static_cast<unsigned long>(c.bleRx),
        static_cast<unsigned long>(c.bleBad),
        static_cast<unsigned long>(c.loraTxOk),
        static_cast<unsigned long>(c.loraTxFail),
        static_cast<int>(c.loraLastTxRc),
        static_cast<unsigned long>(c.loraRxOk),
        static_cast<unsigned long>(c.loraRxCrc),
        static_cast<unsigned long>(c.loraRxBad),
        static_cast<unsigned long>(c.loraDio1),
        static_cast<int>(c.loraLastRssi),
        c.loraLastSnr);
    if (hn > 0) {
        outJson.append(head, static_cast<size_t>(hn));
    }

    bool first = true;
    for (size_t i = 0; i < KOMPI_MAX_FLEET_NODES; ++i) {
        const PeerEntry& p = peers_[i];
        if (!p.active) continue;
        if (!first) outJson.push_back(',');
        first = false;

        int32_t bleAgeS = (p.lastBleRxMs > 0) ? static_cast<int32_t>((nowMs - p.lastBleRxMs) / 1000UL) : -1;
        int32_t loraAgeS = (p.lastLoraRxMs > 0) ? static_cast<int32_t>((nowMs - p.lastLoraRxMs) / 1000UL) : -1;

        char fwJson[28];
        if (p.hasFw && p.fwStr[0] != '\0') {
            std::snprintf(fwJson, sizeof(fwJson), "\"fw\":\"%s\"", p.fwStr);
        } else {
            std::snprintf(fwJson, sizeof(fwJson), "\"fw\":null");
        }

        char pAltJson[24];
        if (p.altValid) {
            std::snprintf(pAltJson, sizeof(pAltJson), "\"alt\":%.1f", halfMetersToAltitudeMeters(p.altHalfM));
        } else {
            std::snprintf(pAltJson, sizeof(pAltJson), "\"alt\":null");
        }

        char pbuf[288];
        int pn = std::snprintf(
            pbuf,
            sizeof(pbuf),
            "{\"id_short\":\"%s\",%s,\"state\":\"%s\",\"is_master\":%s,"
            "\"ble_age_s\":%ld,\"lora_age_s\":%ld,\"rssi\":%d,\"fix\":%s,"
            "\"bat\":%u,\"lat\":%.6f,\"lon\":%.6f,%s}",
            p.shortSuf,
            fwJson,
            peerStateStr(p.state),
            p.isMaster ? "true" : "false",
            static_cast<long>(bleAgeS),
            static_cast<long>(loraAgeS),
            static_cast<int>(p.lastRssi),
            p.gpsValid ? "true" : "false",
            static_cast<unsigned>(p.battery),
            p.gpsValid ? e6ToDeg(p.latE6) : 0.0,
            p.gpsValid ? e6ToDeg(p.lonE6) : 0.0,
            pAltJson);
        if (pn > 0) {
            outJson.append(pbuf, static_cast<size_t>(pn));
        }
    }

    outJson.append("]}");
}

PeerCounts TrackerEngine::peerCounts() const {
    PeerCounts c{};
    for (size_t i = 0; i < KOMPI_MAX_FLEET_NODES; ++i) {
        const PeerEntry& p = peers_[i];
        if (!p.active) continue;
        switch (p.state) {
            case PeerState::ACTIVE_BLE:
                ++c.bleActive;
                ++c.totalActive;
                break;
            case PeerState::ACTIVE_LORA:
                ++c.loraActive;
                ++c.totalActive;
                break;
            case PeerState::MISSING_BLE:
                ++c.missingBle;
                ++c.totalActive;
                break;
            case PeerState::STALE_OFFLINE:
                ++c.staleOffline;
                break;
        }
    }
    return c;
}

bool TrackerEngine::isSlaveBleLinked(uint32_t nowMs) const {
    return hasHeardMaster_ && ((nowMs - lastMasterBleSeenMs_) <= KOMPI_SLAVE_BLE_LOST_MS);
}

}  // namespace kompi
