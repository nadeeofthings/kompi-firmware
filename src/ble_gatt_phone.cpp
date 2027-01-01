#include "ble_gatt_phone.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

#include "ble_chunker.h"
#include "config.h"
#include "ota_manager.h"

namespace kompi {

namespace {
portMUX_TYPE gCfgMux = portMUX_INITIALIZER_UNLOCKED;

NimBLECharacteristic* gCharTelemetry = nullptr;
NimBLECharacteristic* gCharConfig    = nullptr;
NimBLECharacteristic* gCharDevInfo   = nullptr;
NimBLECharacteristic* gCharDiag      = nullptr;
NimBLECharacteristic* gCharOtaCtrl   = nullptr;
NimBLECharacteristic* gCharOtaData   = nullptr;
BleGattPhone*         gInstance      = nullptr;
OtaManager*           gOtaInstance   = nullptr;

bool parseLoraModeString(const String& s, LoraModeConfig& outMode) {
    if (s == "AUTO") {
        outMode = LoraModeConfig::AUTO;
        return true;
    }
    if (s == "FORCE_ON") {
        outMode = LoraModeConfig::FORCE_ON;
        return true;
    }
    if (s == "LORA_ONLY") {
        outMode = LoraModeConfig::LORA_ONLY;
        return true;
    }
    return false;
}

class ConfigCharCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        if (!gInstance) return;
        std::string val = pCharacteristic->getValue();
        gInstance->handleConfigWrite(val);
    }
};

class OtaCtrlCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        if (!gOtaInstance || !gInstance) return;
        std::string val = pCharacteristic->getValue();
        Serial.printf("[OTA-CB] ctrl write (%u B, mtu=%u): %s\n",
                      static_cast<unsigned>(val.size()),
                      static_cast<unsigned>(gInstance->negotiatedMtu()),
                      val.c_str());
        gOtaInstance->onControlWrite(val, gInstance->negotiatedMtu());
    }

    void onSubscribe(
        NimBLECharacteristic* pCharacteristic,
        ble_gap_conn_desc* desc,
        uint16_t subValue) override {
        (void)pCharacteristic;
        (void)desc;
        Serial.printf("[OTA-CB] ctrl subscribe=%u\n", static_cast<unsigned>(subValue));
    }
};

class OtaDataCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        if (!gOtaInstance) return;
        std::string val = pCharacteristic->getValue();
        gOtaInstance->onDataWrite(reinterpret_cast<const uint8_t*>(val.data()), val.size());
    }
};

ConfigCharCallbacks gCfgCallbacks;
OtaCtrlCallbacks    gOtaCtrlCallbacks;
OtaDataCallbacks    gOtaDataCallbacks;
}  // namespace

void BleGattPhone::init(void* nimbleServerPtr, const TrackerConfig& initialCfg, OtaManager* otaMgr) {
    gInstance = this;
    gOtaInstance = otaMgr;
    currentCfg_ = initialCfg;

    auto* server = static_cast<NimBLEServer*>(nimbleServerPtr);
    NimBLEService* svc = server->createService(KOMPI_SERVICE_UUID);

    gCharTelemetry = svc->createCharacteristic(
        KOMPI_CHAR_TELEMETRY_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

    gCharConfig = svc->createCharacteristic(
        KOMPI_CHAR_CONFIG_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY);
    gCharConfig->setCallbacks(&gCfgCallbacks);

    gCharDevInfo = svc->createCharacteristic(
        KOMPI_CHAR_DEVINFO_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

    gCharDiag = svc->createCharacteristic(
        KOMPI_CHAR_DIAG_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

    gCharOtaCtrl = svc->createCharacteristic(
        KOMPI_CHAR_OTA_CTRL_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY);
    gCharOtaCtrl->setCallbacks(&gOtaCtrlCallbacks);

    gCharOtaData = svc->createCharacteristic(
        KOMPI_CHAR_OTA_DATA_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    gCharOtaData->setCallbacks(&gOtaDataCallbacks);

    std::vector<uint8_t> emptyChunk = {0, 0, 1, '[', ']'};
    gCharTelemetry->setValue(emptyChunk.data(), emptyChunk.size());
    gCharConfig->setValue(buildConfigJson(initialCfg));
    gCharDevInfo->setValue(std::string("{}"));
    std::vector<uint8_t> emptyDiag = {0, 0, 1, '{', '}'};
    gCharDiag->setValue(emptyDiag.data(), emptyDiag.size());
    gCharOtaCtrl->setValue(
        std::string("{\"state\":\"idle\",\"fw\":\"" KOMPI_FW_VERSION "\",\"board\":\"" KOMPI_BOARD_ID "\"}"));

    svc->start();
}

std::string BleGattPhone::buildConfigJson(const TrackerConfig& cfg) const {
    JsonDocument doc;
    doc["fw"] = KOMPI_FW_VERSION;
    doc["role"] = (cfg.role == DeviceRole::MASTER) ? "MASTER" : "SLAVE";
    char netBuf[8];
    snprintf(netBuf, sizeof(netBuf), "%04X", cfg.netId);
    doc["net_id"] = netBuf;
    doc["report_interval_ms"] = cfg.reportIntervalMs;
    doc["lora_region"] = TrackerEngine::loraRegionString(cfg.loraRegion);
    doc["lora_mode"] = TrackerEngine::loraModeString(cfg.loraMode);
    doc["lora_tx_power_dbm"] = cfg.loraTxPowerDbm;
    doc["lora_freq_hz"] = cfg.loraFreqHz;
    std::string out;
    serializeJson(doc, out);
    return out;
}

void BleGattPhone::updateConfigSnapshot(const TrackerConfig& cfg) {
    portENTER_CRITICAL(&gCfgMux);
    currentCfg_ = cfg;
    portEXIT_CRITICAL(&gCfgMux);

    if (gCharConfig) {
        gCharConfig->setValue(buildConfigJson(cfg));
    }
}

void BleGattPhone::updateDeviceInfoSnapshot(const std::string& devInfoJson, bool notifyNow) {
    if (!gCharDevInfo) return;
    gCharDevInfo->setValue(devInfoJson);
    if (phoneConnected_ && notifyNow) {
        gCharDevInfo->notify();
    }
}

void BleGattPhone::notifyTelemetryJson(const std::string& jsonArray) {
    if (!gCharTelemetry) return;

    std::vector<std::vector<uint8_t>> chunks;
    uint8_t msgId = nextMsgId_++;
    if (!splitIntoChunks(msgId, jsonArray, mtu_, chunks) || chunks.empty()) {
        return;
    }

    gCharTelemetry->setValue(chunks[0].data(), chunks[0].size());
    if (!phoneConnected_) {
        return;
    }

    for (const auto& chunk : chunks) {
        gCharTelemetry->setValue(chunk.data(), chunk.size());
        gCharTelemetry->notify();
        delay(4);
    }
}

void BleGattPhone::notifyDiagnosticsJson(const std::string& diagJson) {
    if (!gCharDiag) return;

    std::vector<std::vector<uint8_t>> chunks;
    uint8_t msgId = nextDiagMsgId_++;
    if (!splitIntoChunks(msgId, diagJson, mtu_, chunks) || chunks.empty()) {
        return;
    }

    gCharDiag->setValue(chunks[0].data(), chunks[0].size());
    if (!phoneConnected_) {
        return;
    }

    for (const auto& chunk : chunks) {
        gCharDiag->setValue(chunk.data(), chunk.size());
        gCharDiag->notify();
        delay(4);
    }
}

void BleGattPhone::notifyOtaStatus(const std::string& statusJson) {
    if (!gCharOtaCtrl) return;
    gCharOtaCtrl->setValue(statusJson);
    if (!phoneConnected_) return;

    if (gCharOtaCtrl->getSubscribedCount() == 0) {
        Serial.printf("[OTA] notify skipped (no subscriber): %s\n", statusJson.c_str());
        return;
    }
    gCharOtaCtrl->notify();
    delay(5);
}

void BleGattPhone::onClientConnect(uint16_t mtu) {
    phoneConnected_ = true;
    mtu_ = (mtu >= 23) ? mtu : 23;
}

void BleGattPhone::onClientDisconnect() {
    phoneConnected_ = false;
    mtu_ = 23;
    if (gOtaInstance) {
        gOtaInstance->onClientDisconnect();
    }
}

void BleGattPhone::updateNegotiatedMtu(uint16_t mtu) {
    if (mtu >= 23) {
        mtu_ = mtu;
    }
}

void BleGattPhone::handleConfigWrite(const std::string& rawJson) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, rawJson);
    if (err) {
        if (gCharConfig) {
            gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"invalid json\"}"));
            if (phoneConnected_) gCharConfig->notify();
        }
        return;
    }

    portENTER_CRITICAL(&gCfgMux);
    TrackerConfig next = currentCfg_;
    portEXIT_CRITICAL(&gCfgMux);

    bool cfgModified = false;
    bool hasBcast = false;
    LoraModeConfig bcastMode = LoraModeConfig::AUTO;
    bool regionExplicit = false;
    bool freqExplicit = false;
    bool hasRegionBcast = false;
    LoraRegion bcastRegion = LoraRegion::AU915;

    if (doc["role"].is<const char*>()) {
        String r = doc["role"].as<const char*>();
        r.toUpperCase();
        if (r == "MASTER") {
            next.role = DeviceRole::MASTER;
            cfgModified = true;
        } else if (r == "SLAVE") {
            next.role = DeviceRole::SLAVE;
            cfgModified = true;
        } else {
            if (gCharConfig) {
                gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"invalid role\"}"));
                if (phoneConnected_) gCharConfig->notify();
            }
            return;
        }
    }

    if (doc["net_id"].is<const char*>()) {
        uint32_t parsed = strtoul(doc["net_id"].as<const char*>(), nullptr, 16);
        if (parsed >= 1 && parsed <= 0xFFFF) {
            next.netId = static_cast<uint16_t>(parsed);
            cfgModified = true;
        }
    } else if (doc["net_id"].is<uint32_t>()) {
        uint32_t parsed = doc["net_id"].as<uint32_t>();
        if (parsed >= 1 && parsed <= 0xFFFF) {
            next.netId = static_cast<uint16_t>(parsed);
            cfgModified = true;
        }
    }

    if (doc["report_interval_ms"].is<uint32_t>()) {
        uint32_t ms = doc["report_interval_ms"].as<uint32_t>();
        if (ms < KOMPI_MIN_REPORT_MS) ms = KOMPI_MIN_REPORT_MS;
        if (ms > KOMPI_MAX_REPORT_MS) ms = KOMPI_MAX_REPORT_MS;
        next.reportIntervalMs = ms;
        cfgModified = true;
    }

    if (doc["lora_mode"].is<const char*>()) {
        String lm = doc["lora_mode"].as<const char*>();
        lm.toUpperCase();
        LoraModeConfig parsedMode = LoraModeConfig::AUTO;
        if (parseLoraModeString(lm, parsedMode)) {
            next.loraMode = parsedMode;
            cfgModified = true;
        } else {
            if (gCharConfig) {
                gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"invalid lora_mode\"}"));
                if (phoneConnected_) gCharConfig->notify();
            }
            return;
        }
    }

    if (doc["broadcast_lora_mode"].is<const char*>()) {
        String blm = doc["broadcast_lora_mode"].as<const char*>();
        blm.toUpperCase();
        if (parseLoraModeString(blm, bcastMode)) {
            next.loraMode = bcastMode;
            cfgModified = true;
            hasBcast = true;
        } else {
            if (gCharConfig) {
                gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"invalid broadcast_lora_mode\"}"));
                if (phoneConnected_) gCharConfig->notify();
            }
            return;
        }
    }

    if (doc["lora_region"].is<const char*>()) {
        LoraRegion parsedReg = LoraRegion::AU915;
        if (TrackerEngine::parseLoraRegionString(doc["lora_region"].as<const char*>(), parsedReg)) {
            next.loraRegion = parsedReg;
            regionExplicit = true;
            cfgModified = true;
        } else {
            if (gCharConfig) {
                gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"invalid lora_region\"}"));
                if (phoneConnected_) gCharConfig->notify();
            }
            return;
        }
    }

    if (doc["broadcast_lora_region"].is<const char*>()) {
        if (TrackerEngine::parseLoraRegionString(doc["broadcast_lora_region"].as<const char*>(), bcastRegion)) {
            next.loraRegion = bcastRegion;
            regionExplicit = true;
            hasRegionBcast = true;
            cfgModified = true;
        } else {
            if (gCharConfig) {
                gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"invalid broadcast_lora_region\"}"));
                if (phoneConnected_) gCharConfig->notify();
            }
            return;
        }
    }

    if (doc["lora_tx_power_dbm"].is<int>()) {
        next.loraTxPowerDbm = static_cast<int8_t>(doc["lora_tx_power_dbm"].as<int>());
        cfgModified = true;
    }

    if (doc["lora_freq_hz"].is<uint32_t>()) {
        uint32_t f = doc["lora_freq_hz"].as<uint32_t>();
        freqExplicit = true;
        if (regionExplicit) {
            if (!TrackerEngine::isFreqValidForRegion(next.loraRegion, f)) {
                if (gCharConfig) {
                    gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"lora_freq_hz out of range for region\"}"));
                    if (phoneConnected_) gCharConfig->notify();
                }
                return;
            }
        } else if (!TrackerEngine::isFreqValidForRegion(next.loraRegion, f)) {
            if (TrackerEngine::isFreqValidForRegion(LoraRegion::EU868, f)) {
                next.loraRegion = LoraRegion::EU868;
            } else if (TrackerEngine::isFreqValidForRegion(LoraRegion::US915, f)) {
                next.loraRegion = LoraRegion::US915;
            } else {
                if (gCharConfig) {
                    gCharConfig->setValue(std::string("{\"ok\":false,\"error\":\"invalid lora_freq_hz\"}"));
                    if (phoneConnected_) gCharConfig->notify();
                }
                return;
            }
        }
        next.loraFreqHz = f;
        cfgModified = true;
    }

    if (regionExplicit && !freqExplicit) {
        next.loraFreqHz = TrackerEngine::defaultFreqForRegion(next.loraRegion);
    }

    TrackerEngine::sanitizeLoraConfig(next);

    portENTER_CRITICAL(&gCfgMux);
    if (cfgModified) {
        currentCfg_ = next;
        pendingUpdate_.hasUpdate = true;
        pendingUpdate_.newConfig = next;
    }
    if (hasBcast) {
        pendingUpdate_.broadcastLoraMode = true;
        pendingUpdate_.broadcastMode = bcastMode;
    }
    if (hasRegionBcast) {
        pendingUpdate_.broadcastLoraRegion = true;
        pendingUpdate_.broadcastRegion = bcastRegion;
    }
    if (doc["epoch_ms"].is<uint64_t>()) {
        pendingUpdate_.hasEpochSeed = true;
        pendingUpdate_.epochSeedMs = doc["epoch_ms"].as<uint64_t>();
    }
    if (doc["request_snapshot"].is<bool>() && doc["request_snapshot"].as<bool>()) {
        pendingUpdate_.requestSnapshot = true;
    }
    if (doc["request_diag"].is<bool>() && doc["request_diag"].as<bool>()) {
        pendingUpdate_.requestDiag = true;
    }
    if (doc["lora_tx_test"].is<bool>() && doc["lora_tx_test"].as<bool>()) {
        pendingUpdate_.requestLoraTxTest = true;
    }
    if (doc["reboot"].is<bool>() && doc["reboot"].as<bool>()) {
        pendingUpdate_.requestReboot = true;
    }
    if (doc["power_off"].is<bool>() && doc["power_off"].as<bool>()) {
        pendingUpdate_.requestPowerOff = true;
    }
    if (doc["broadcast_power_off"].is<bool>() && doc["broadcast_power_off"].as<bool>()) {
        pendingUpdate_.broadcastPowerOff = true;
    }
    portEXIT_CRITICAL(&gCfgMux);

    JsonDocument ack;
    ack["ok"] = true;
    ack["role"] = (next.role == DeviceRole::MASTER) ? "MASTER" : "SLAVE";
    char netBuf[8];
    snprintf(netBuf, sizeof(netBuf), "%04X", next.netId);
    ack["net_id"] = netBuf;
    ack["report_interval_ms"] = next.reportIntervalMs;
    ack["lora_region"] = TrackerEngine::loraRegionString(next.loraRegion);
    ack["lora_mode"] = TrackerEngine::loraModeString(next.loraMode);
    ack["lora_tx_power_dbm"] = next.loraTxPowerDbm;
    ack["lora_freq_hz"] = next.loraFreqHz;
    if (hasBcast) {
        ack["broadcast_lora_mode"] = TrackerEngine::loraModeString(bcastMode);
    }
    if (hasRegionBcast) {
        ack["broadcast_lora_region"] = TrackerEngine::loraRegionString(bcastRegion);
    }
    if (doc["power_off"].is<bool>() && doc["power_off"].as<bool>()) {
        ack["power_off"] = true;
    }
    if (doc["broadcast_power_off"].is<bool>() && doc["broadcast_power_off"].as<bool>()) {
        ack["broadcast_power_off"] = true;
    }
    std::string ackStr;
    serializeJson(ack, ackStr);

    if (gCharConfig) {
        gCharConfig->setValue(ackStr);
        if (phoneConnected_) {
            gCharConfig->notify();
        }
    }
}

PhoneConfigUpdate BleGattPhone::consumePendingUpdate() {
    PhoneConfigUpdate copy{};
    portENTER_CRITICAL(&gCfgMux);
    copy = pendingUpdate_;
    pendingUpdate_ = PhoneConfigUpdate{};
    portEXIT_CRITICAL(&gCfgMux);
    return copy;
}

}  // namespace kompi
#endif
