#pragma once

#include <stdint.h>
#include <string>

#include "tracker_engine.h"

namespace kompi {

class OtaManager;

struct PhoneConfigUpdate {
    bool           hasUpdate          = false;
    TrackerConfig  newConfig{};
    bool           broadcastLoraMode  = false;
    LoraModeConfig broadcastMode      = LoraModeConfig::AUTO;
    bool           broadcastLoraRegion = false;
    LoraRegion     broadcastRegion     = LoraRegion::AU915;
    bool           hasEpochSeed       = false;
    uint64_t       epochSeedMs        = 0;
    bool           requestSnapshot    = false;
    bool           requestDiag        = false;
    bool           requestLoraTxTest   = false;
    bool           requestReboot       = false;
    bool           requestPowerOff     = false;
    bool           broadcastPowerOff   = false;
};

class BleGattPhone {
public:
    /// Attach Kompi GATT Service & Characteristics to an already-initialized NimBLEServer.
    void init(void* nimbleServerPtr, const TrackerConfig& initialCfg, OtaManager* otaMgr = nullptr);

    void updateConfigSnapshot(const TrackerConfig& cfg);
    void updateDeviceInfoSnapshot(const std::string& devInfoJson, bool notifyNow = true);

    /// Push a full fleet JSON array to subscribed phone (chunked according to negotiated MTU).
    void notifyTelemetryJson(const std::string& jsonArray);

    /// Push a full diagnostics JSON object to subscribed phone (chunked according to negotiated MTU).
    void notifyDiagnosticsJson(const std::string& diagJson);

    /// Push an OTA control/progress JSON status string on 7a1f0006-...
    void notifyOtaStatus(const std::string& statusJson);

    /// Pop any pending config/command write received from the phone BLE task.
    PhoneConfigUpdate consumePendingUpdate();

    bool     isPhoneConnected() const { return phoneConnected_; }
    uint16_t negotiatedMtu() const { return mtu_; }

    // Called from NimBLE server callbacks
    void onClientConnect(uint16_t mtu);
    void onClientDisconnect();
    void updateNegotiatedMtu(uint16_t mtu);

    // Called from NimBLE characteristic callback
    void handleConfigWrite(const std::string& rawJson);

private:
    std::string buildConfigJson(const TrackerConfig& cfg) const;

    TrackerConfig     currentCfg_{};
    PhoneConfigUpdate pendingUpdate_{};
    bool              phoneConnected_ = false;
    uint16_t          mtu_            = 23;
    uint8_t           nextMsgId_      = 1;
    uint8_t           nextDiagMsgId_  = 1;
};

}  // namespace kompi
