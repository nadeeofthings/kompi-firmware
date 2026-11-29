#pragma once

#include <stdint.h>
#include "ble_gatt_phone.h"
#include "protocol.h"
#include "tracker_engine.h"

namespace kompi {

struct BleRxItem {
    MeshPacket pkt{};
    int16_t    rssi = 0;
};

struct BleMeshStats {
    uint32_t totalAdvSeen  = 0;
    uint32_t kompiMfgSeen  = 0;
    uint32_t meshRxValid   = 0;
    uint32_t meshRxInvalid = 0;
    uint32_t meshTxBursts  = 0;
    int16_t  lastAnyRssi   = 0;
};

class BleMeshManager {
public:
    void init(
        const char* shortSuffix,
        const TrackerConfig& cfg,
        BleGattPhone* phoneGatt,
        OtaManager* otaMgr = nullptr);

    void setOtaMode(bool active);
    bool isOtaMode() const { return otaMode_; }

    void updateAdvertisementMeta(
        DeviceRole role,
        uint8_t battery,
        uint8_t peerCount,
        bool gpsFix,
        bool loraActive);

    /// Queue a 26-byte MeshPacket for non-connectable BLE burst broadcast after optional delayMs.
    void enqueueMeshTx(const MeshPacket& pkt, uint32_t delayMs = 0);

    /// Drive ADV burst state machine and drain received BLE mesh packets.
    void poll(uint32_t nowMs);

    /// Pop next received and CRC-validated MeshPacket from the passive BLE scanner.
    bool popRxPacket(uint16_t expectedNetId, BleRxItem& outItem);

    const char*  deviceName() const { return deviceName_; }
    BleMeshStats stats() const;

private:
    void startPhoneAdvertising();
    void startMeshBurstAdvertising(const MeshPacket& pkt);

    static constexpr size_t TX_QUEUE_CAP = 12;

    struct TxJob {
        bool       active   = false;
        uint32_t   readyAt  = 0;
        MeshPacket pkt{};
    };

    char          deviceName_[20] = {0};
    char          shortSuffix_[5] = {0};
    BleGattPhone* phoneGatt_      = nullptr;

    DeviceRole    advRole_        = DeviceRole::SLAVE;
    uint8_t       advBattery_     = 0;
    uint8_t       advPeerCount_   = 0;
    bool          advGpsFix_      = false;
    bool          advLoraActive_  = false;

    TxJob         txQueue_[TX_QUEUE_CAP];
    bool          inMeshBurst_    = false;
    uint32_t      burstEndMs_     = 0;
    bool          phoneAdvActive_ = false;
    bool          otaMode_        = false;
    uint32_t      meshTxBursts_   = 0;
    uint32_t      meshRxValid_    = 0;
    uint32_t      meshRxInvalid_  = 0;
};

}  // namespace kompi
