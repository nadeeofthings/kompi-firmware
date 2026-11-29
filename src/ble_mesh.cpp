#include "ble_mesh.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

#include "config.h"

namespace kompi {

namespace {
portMUX_TYPE gBleRxMux = portMUX_INITIALIZER_UNLOCKED;

struct RawBleRx {
    uint8_t data[MESH_PACKET_SIZE];
    int16_t rssi;
};

constexpr size_t RAW_RX_CAP = 24;
RawBleRx gRawRxRing[RAW_RX_CAP];
size_t   gRawRxHead     = 0;
size_t   gRawRxTail     = 0;
uint32_t gTotalAdvSeen  = 0;
uint32_t gKompiMfgSeen  = 0;
int16_t  gLastAnyRssi   = 0;

BleGattPhone* gPhoneGattRef = nullptr;

class KompiServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
        (void)pServer;
        if (gPhoneGattRef) {
            uint16_t mtu = NimBLEDevice::getServer()->getPeerMTU(desc->conn_handle);
            gPhoneGattRef->onClientConnect(mtu);
        }
    }

    void onDisconnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
        (void)pServer;
        (void)desc;
        if (gPhoneGattRef) {
            gPhoneGattRef->onClientDisconnect();
        }
    }

    void onMTUChange(uint16_t MTU, ble_gap_conn_desc* desc) override {
        (void)desc;
        Serial.printf("[BLE] Peer MTU updated: %u\n", static_cast<unsigned>(MTU));
        if (gPhoneGattRef) {
            gPhoneGattRef->updateNegotiatedMtu(MTU);
        }
    }
};

class KompiScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* dev) override {
        int16_t rssi = static_cast<int16_t>(dev->getRSSI());
        portENTER_CRITICAL(&gBleRxMux);
        ++gTotalAdvSeen;
        gLastAnyRssi = rssi;
        portEXIT_CRITICAL(&gBleRxMux);

        if (!dev->haveManufacturerData()) return;
        std::string mfg = dev->getManufacturerData();
        // Expect 2-byte Company ID (0x4B50 LE: 0x50, 0x4B) + 26-byte MeshPacket
        if (mfg.size() != (2 + MESH_PACKET_SIZE)) return;

        const auto* bytes = reinterpret_cast<const uint8_t*>(mfg.data());
        uint16_t cid = static_cast<uint16_t>(bytes[0]) | (static_cast<uint16_t>(bytes[1]) << 8);
        if (cid != KOMPI_COMPANY_ID) return;

        portENTER_CRITICAL(&gBleRxMux);
        ++gKompiMfgSeen;
        size_t nextHead = (gRawRxHead + 1) % RAW_RX_CAP;
        if (nextHead != gRawRxTail) {
            memcpy(gRawRxRing[gRawRxHead].data, bytes + 2, MESH_PACKET_SIZE);
            gRawRxRing[gRawRxHead].rssi = rssi;
            gRawRxHead = nextHead;
        }
        portEXIT_CRITICAL(&gBleRxMux);
    }
};

KompiServerCallbacks gServerCb;
KompiScanCallbacks   gScanCb;
}  // namespace

void BleMeshManager::init(
    const char* shortSuffix,
    const TrackerConfig& cfg,
    BleGattPhone* phoneGatt,
    OtaManager* otaMgr) {
    strncpy(shortSuffix_, shortSuffix, sizeof(shortSuffix_) - 1);
    shortSuffix_[sizeof(shortSuffix_) - 1] = '\0';
    phoneGatt_ = phoneGatt;
    gPhoneGattRef = phoneGatt;
    advRole_ = cfg.role;

    snprintf(deviceName_, sizeof(deviceName_), "KOMPI-%c-%s",
             (advRole_ == DeviceRole::MASTER) ? 'M' : 'S', shortSuffix_);

    NimBLEDevice::init(deviceName_);
    NimBLEDevice::setMTU(KOMPI_BLE_PREFERRED_MTU);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);

    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(&gServerCb);
    server->advertiseOnDisconnect(false);

    if (phoneGatt_) {
        phoneGatt_->init(server, cfg, otaMgr);
    }

    // Start GATT server BEFORE starting GAP scan/advertising, because NimBLE's
    // ble_gatts_start() requires no active GAP procedures (ble_gap_disc_active == false).
    server->start();
    startPhoneAdvertising();

    // Continuous passive observer scan (setMaxResults(0) prevents heap growth)
    NimBLEScan* scan = NimBLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&gScanCb, true);
    scan->setActiveScan(false);
    scan->setInterval(100);
    scan->setWindow(50);
    scan->setMaxResults(0);
    scan->start(0, nullptr, false);

    Serial.printf("[BLE] Initialized as %s (MTU=%d)\n", deviceName_, KOMPI_BLE_PREFERRED_MTU);
}

void BleMeshManager::updateAdvertisementMeta(
    DeviceRole role,
    uint8_t battery,
    uint8_t peerCount,
    bool gpsFix,
    bool loraActive) {
    bool roleChanged = (role != advRole_);
    advRole_ = role;
    advBattery_ = battery;
    advPeerCount_ = peerCount;
    advGpsFix_ = gpsFix;
    advLoraActive_ = loraActive;

    if (roleChanged) {
        snprintf(deviceName_, sizeof(deviceName_), "KOMPI-%c-%s",
                 (advRole_ == DeviceRole::MASTER) ? 'M' : 'S', shortSuffix_);
        NimBLEDevice::setDeviceName(deviceName_);
        if (!inMeshBurst_ && !(phoneGatt_ && phoneGatt_->isPhoneConnected())) {
            startPhoneAdvertising();
        }
    }
}

void BleMeshManager::startPhoneAdvertising() {
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->stop();

    NimBLEAdvertisementData advData;
    advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    advData.setCompleteServices(NimBLEUUID(KOMPI_SERVICE_UUID));

    NimBLEAdvertisementData scanResp;
    scanResp.setName(deviceName_);

    uint8_t info[7];
    info[0] = static_cast<uint8_t>(KOMPI_COMPANY_ID & 0xFFU);
    info[1] = static_cast<uint8_t>((KOMPI_COMPANY_ID >> 8) & 0xFFU);
    info[2] = KOMPI_BLE_AD_INFO_TYPE;
    info[3] = static_cast<uint8_t>(advRole_);
    info[4] = advBattery_;
    info[5] = advPeerCount_;
    info[6] = static_cast<uint8_t>(
        (advGpsFix_ ? 0x01U : 0x00U) |
        (advLoraActive_ ? 0x02U : 0x00U) |
        ((phoneGatt_ && phoneGatt_->isPhoneConnected()) ? 0x04U : 0x00U));
    scanResp.setManufacturerData(std::string(reinterpret_cast<const char*>(info), sizeof(info)));

    adv->setAdvertisementType(BLE_GAP_CONN_MODE_UND);
    adv->setScanResponse(true);
    adv->setMinInterval(160);  // 100 ms
    adv->setMaxInterval(240);  // 150 ms
    adv->setAdvertisementData(advData);
    adv->setScanResponseData(scanResp);
    adv->start();

    phoneAdvActive_ = true;
    inMeshBurst_ = false;
}

void BleMeshManager::startMeshBurstAdvertising(const MeshPacket& pkt) {
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->stop();

    uint8_t mfg[2 + MESH_PACKET_SIZE];
    mfg[0] = static_cast<uint8_t>(KOMPI_COMPANY_ID & 0xFFU);
    mfg[1] = static_cast<uint8_t>((KOMPI_COMPANY_ID >> 8) & 0xFFU);
    encodePacket(pkt, mfg + 2);

    // Non-connectable legacy ADV without Flags fits 30-byte Manufacturer Data within 31-byte limit.
    NimBLEAdvertisementData meshAdv;
    meshAdv.setManufacturerData(std::string(reinterpret_cast<const char*>(mfg), sizeof(mfg)));

    adv->setAdvertisementType(BLE_GAP_CONN_MODE_NON);
    adv->setScanResponse(false);
    adv->setMinInterval(32);  // 20 ms
    adv->setMaxInterval(48);  // 30 ms
    adv->setAdvertisementData(meshAdv);
    adv->start();

    phoneAdvActive_ = false;
    inMeshBurst_ = true;
    ++meshTxBursts_;
    burstEndMs_ = millis() + KOMPI_BLE_MESH_TX_BURST_MS;
}

void BleMeshManager::setOtaMode(bool active) {
    if (otaMode_ == active) return;
    otaMode_ = active;
    if (active) {
        NimBLEDevice::getScan()->stop();
        NimBLEDevice::getAdvertising()->stop();
        for (size_t i = 0; i < TX_QUEUE_CAP; ++i) {
            txQueue_[i].active = false;
        }
        inMeshBurst_ = false;
        phoneAdvActive_ = false;
        Serial.println("[BLE] Paused mesh scan/advertising for BLE OTA");
    } else {
        NimBLEScan* scan = NimBLEDevice::getScan();
        scan->start(0, nullptr, false);
        Serial.println("[BLE] Resumed mesh scan/advertising after BLE OTA");
    }
}

void BleMeshManager::enqueueMeshTx(const MeshPacket& pkt, uint32_t delayMs) {
    if (otaMode_) return;
    uint32_t readyAt = millis() + delayMs;
    for (size_t i = 0; i < TX_QUEUE_CAP; ++i) {
        if (!txQueue_[i].active) {
            txQueue_[i].active = true;
            txQueue_[i].readyAt = readyAt;
            txQueue_[i].pkt = pkt;
            return;
        }
    }
    // Queue full: overwrite oldest slot
    txQueue_[0].active = true;
    txQueue_[0].readyAt = readyAt;
    txQueue_[0].pkt = pkt;
}

void BleMeshManager::poll(uint32_t nowMs) {
    if (otaMode_) return;
    bool phoneConnected = (phoneGatt_ && phoneGatt_->isPhoneConnected());

    if (inMeshBurst_) {
        if (static_cast<int32_t>(nowMs - burstEndMs_) >= 0) {
            NimBLEDevice::getAdvertising()->stop();
            inMeshBurst_ = false;
        } else {
            return;
        }
    }

    int bestIdx = -1;
    for (size_t i = 0; i < TX_QUEUE_CAP; ++i) {
        if (txQueue_[i].active && static_cast<int32_t>(nowMs - txQueue_[i].readyAt) >= 0) {
            bestIdx = static_cast<int>(i);
            break;
        }
    }

    if (bestIdx >= 0) {
        MeshPacket pkt = txQueue_[bestIdx].pkt;
        txQueue_[bestIdx].active = false;
        startMeshBurstAdvertising(pkt);
        return;
    }

    if (!phoneConnected && !phoneAdvActive_) {
        startPhoneAdvertising();
    } else if (phoneConnected && phoneAdvActive_) {
        phoneAdvActive_ = false;
    }
}

bool BleMeshManager::popRxPacket(uint16_t expectedNetId, BleRxItem& outItem) {
    RawBleRx raw{};
    bool hasItem = false;

    portENTER_CRITICAL(&gBleRxMux);
    if (gRawRxTail != gRawRxHead) {
        raw = gRawRxRing[gRawRxTail];
        gRawRxTail = (gRawRxTail + 1) % RAW_RX_CAP;
        hasItem = true;
    }
    portEXIT_CRITICAL(&gBleRxMux);

    if (!hasItem) return false;
    if (!decodeAndValidatePacket(raw.data, MESH_PACKET_SIZE, expectedNetId, outItem.pkt)) {
        ++meshRxInvalid_;
        return false;
    }
    ++meshRxValid_;
    outItem.rssi = raw.rssi;
    return true;
}

BleMeshStats BleMeshManager::stats() const {
    BleMeshStats s{};
    portENTER_CRITICAL(&gBleRxMux);
    s.totalAdvSeen = gTotalAdvSeen;
    s.kompiMfgSeen = gKompiMfgSeen;
    s.lastAnyRssi = gLastAnyRssi;
    portEXIT_CRITICAL(&gBleRxMux);
    s.meshRxValid = meshRxValid_;
    s.meshRxInvalid = meshRxInvalid_;
    s.meshTxBursts = meshTxBursts_;
    return s;
}

}  // namespace kompi
#endif
