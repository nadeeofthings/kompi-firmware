#include "lora_manager.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>
#include "driver/rtc_io.h"
#include "board_pins.h"
#include "config.h"

namespace kompi {

namespace {
SPIClass gLoraSpi(HSPI);
Module   gLoraMod(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY, gLoraSpi);
SX1262   gRadio(&gLoraMod);

volatile bool     gDio1Flag = false;
volatile uint32_t gDio1Count = 0;

void IRAM_ATTR onLoraDio1() {
    gDio1Flag = true;
    ++gDio1Count;
}

inline int8_t targetDbmToSxPower(int8_t targetDbm) {
#if defined(KOMPI_BOARD_TRACKER_V2)
    return kct8103lTrackerV2TargetDbmToSx1262Power(targetDbm);
#elif defined(USE_GC1109_PA) && !defined(USE_KCT8103L_PA)
    return gc1109TargetDbmToSx1262Power(targetDbm);
#else
    return kct8103lTargetDbmToSx1262Power(targetDbm);
#endif
}

inline const char* femChipName() {
#if defined(USE_GC1109_PA) && !defined(USE_KCT8103L_PA)
    return "GC1109";
#else
    return "KCT8103L";
#endif
}
}  // namespace

void LoraManager::femPowerRx() {
    rtc_gpio_hold_dis(static_cast<gpio_num_t>(PIN_LORA_FEM_PWR));
    rtc_gpio_hold_dis(static_cast<gpio_num_t>(PIN_LORA_FEM_EN));
    pinMode(PIN_LORA_FEM_PWR, OUTPUT);
    pinMode(PIN_LORA_FEM_EN, OUTPUT);

#if defined(USE_GC1109_PA) && !defined(USE_KCT8103L_PA)
    pinMode(PIN_LORA_FEM_PA, OUTPUT);
    digitalWrite(PIN_LORA_FEM_PA, LOW);   // GC1109 RX / LNA path
    digitalWrite(PIN_LORA_FEM_PWR, HIGH); // Vfem LDO ON
    delay(1);
    digitalWrite(PIN_LORA_FEM_EN, HIGH);  // GC1109 CSD ON
    delay(1);
#else
    // KCT8103L (V4.3): VFEM(7)=HIGH, CSD(2)=HIGH, CTX(5)=LOW (RX LNA active)
    pinMode(PIN_LORA_FEM_CTX, OUTPUT);
    digitalWrite(PIN_LORA_FEM_PWR, HIGH);
    delay(1);
    digitalWrite(PIN_LORA_FEM_EN, HIGH);
    delay(1);
    digitalWrite(PIN_LORA_FEM_CTX, LOW);
    delay(1);
#endif
}

void LoraManager::femPowerTx() {
    rtc_gpio_hold_dis(static_cast<gpio_num_t>(PIN_LORA_FEM_PWR));
    rtc_gpio_hold_dis(static_cast<gpio_num_t>(PIN_LORA_FEM_EN));
    pinMode(PIN_LORA_FEM_PWR, OUTPUT);
    pinMode(PIN_LORA_FEM_EN, OUTPUT);

#if defined(USE_GC1109_PA) && !defined(USE_KCT8103L_PA)
    pinMode(PIN_LORA_FEM_PA, OUTPUT);
    digitalWrite(PIN_LORA_FEM_PWR, HIGH);
    delay(1);
    digitalWrite(PIN_LORA_FEM_EN, HIGH);
    delay(1);
    digitalWrite(PIN_LORA_FEM_PA, HIGH);  // GC1109 TX PA ON
    delay(2);
#else
    // KCT8103L (V4.3): VFEM(7)=HIGH, CSD(2)=HIGH, CTX(5)=HIGH (TX PA active)
    pinMode(PIN_LORA_FEM_CTX, OUTPUT);
    digitalWrite(PIN_LORA_FEM_PWR, HIGH);
    delay(1);
    digitalWrite(PIN_LORA_FEM_EN, HIGH);
    delay(1);
    digitalWrite(PIN_LORA_FEM_CTX, HIGH);
    delay(2);
#endif
}

void LoraManager::femPowerOff() {
    pinMode(PIN_LORA_FEM_EN, OUTPUT);
    pinMode(PIN_LORA_FEM_PWR, OUTPUT);
#if defined(USE_GC1109_PA) && !defined(USE_KCT8103L_PA)
    pinMode(PIN_LORA_FEM_PA, OUTPUT);
    digitalWrite(PIN_LORA_FEM_PA, LOW);
#else
    pinMode(PIN_LORA_FEM_CTX, OUTPUT);
    digitalWrite(PIN_LORA_FEM_CTX, LOW);
#endif
    digitalWrite(PIN_LORA_FEM_EN, LOW);
    digitalWrite(PIN_LORA_FEM_PWR, LOW);
}

bool LoraManager::init(uint32_t freqHz, int8_t txPowerDbm) {
    freqHz_ = freqHz;
    txPowerDbm_ = txPowerDbm;

    gLoraSpi.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);

    femPowerRx();

    float freqMhz = static_cast<float>(freqHz_) / 1e6f;
    int8_t sxPower = targetDbmToSxPower(txPowerDbm_);

    int16_t rc = gRadio.begin(
        freqMhz,
        KOMPI_LORA_BW_KHZ,
        KOMPI_LORA_SF,
        KOMPI_LORA_CR,
        KOMPI_LORA_SYNC_WORD,
        sxPower,
        KOMPI_LORA_PREAMBLE_LEN,
        1.8f,   // DIO3 1.8V TCXO
        false   // Use DC-DC converter
    );

    if (rc != RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] SX1262 begin failed: %d\n", rc);
        femPowerOff();
        initialized_ = false;
        stats_.initialized = false;
        return false;
    }

    gRadio.setDio2AsRfSwitch(true);
    gRadio.setRxBoostedGainMode(true);
    gRadio.setCRC(true);
    gRadio.setDio1Action(onLoraDio1);

    initialized_ = true;
    stats_.initialized = true;
    sleepAndPowerDownFem();
    Serial.printf("[LoRa] SX1262 + %s ready: %.3f MHz, target=%d dBm (sx=%d dBm)\n",
                  femChipName(), freqMhz, txPowerDbm_, sxPower);
    return true;
}

void LoraManager::reconfigure(uint32_t freqHz, int8_t txPowerDbm) {
    if (!initialized_) return;
    bool changed = (freqHz != freqHz_) || (txPowerDbm != txPowerDbm_);
    freqHz_ = freqHz;
    txPowerDbm_ = txPowerDbm;
    if (!changed) return;

    bool wasRx = wantRx_;
    float freqMhz = static_cast<float>(freqHz_) / 1e6f;
    int8_t sxPower = targetDbmToSxPower(txPowerDbm_);
    gRadio.standby();
    gRadio.setFrequency(freqMhz);
    gRadio.setOutputPower(sxPower);
    if (wasRx) {
        startRxInternal();
    } else {
        sleepAndPowerDownFem();
    }
    Serial.printf("[LoRa] Reconfigured: %.3f MHz, target=%d dBm (sx=%d dBm)\n",
                  freqMhz, txPowerDbm_, sxPower);
}

void LoraManager::startRxInternal() {
    if (!initialized_) return;
    femPowerRx();
    int16_t sbRc = gRadio.standby();
    if (sbRc != RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] RX standby wake err: %d\n", sbRc);
    }
    gRadio.setDio2AsRfSwitch(true);
    gRadio.setRxBoostedGainMode(true);
    gDio1Flag = false;
    int16_t rc = gRadio.startReceive();
    stats_.lastRxRc = rc;
    if (rc == RADIOLIB_ERR_NONE) {
        state_ = LoraRadioState::RX_LISTENING;
    } else {
        Serial.printf("[LoRa] startReceive failed: %d\n", rc);
        state_ = LoraRadioState::IDLE;
    }
}

void LoraManager::setRxEnabled(bool enable) {
    wantRx_ = enable;
    if (!initialized_) return;
    if (state_ == LoraRadioState::TX_IN_PROGRESS) {
        return;
    }
    if (enable && state_ != LoraRadioState::RX_LISTENING) {
        startRxInternal();
    } else if (!enable && state_ == LoraRadioState::RX_LISTENING) {
        sleepAndPowerDownFem();
    }
}

bool LoraManager::transmitPacket(const MeshPacket& pkt) {
    if (!initialized_) return false;

    uint8_t wire[MESH_PACKET_SIZE];
    encodePacket(pkt, wire);

    femPowerTx();
    // Explicitly wake SX1262 from sleep(true) before startTransmit (RadioLib stageMode TX does not call standby).
    int16_t sbRc = gRadio.standby();
    if (sbRc != RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] TX standby wake err: %d\n", sbRc);
    }
    gRadio.setDio2AsRfSwitch(true);
    gDio1Flag = false;
    int16_t rc = gRadio.startTransmit(wire, MESH_PACKET_SIZE);
    stats_.lastTxRc = rc;
    if (rc != RADIOLIB_ERR_NONE) {
        ++stats_.txFail;
        Serial.printf("[LoRa] startTransmit failed: %d\n", rc);
        if (wantRx_) {
            startRxInternal();
        } else {
            sleepAndPowerDownFem();
        }
        return false;
    }
    state_ = LoraRadioState::TX_IN_PROGRESS;
    txStartMs_ = millis();
    return true;
}

bool LoraManager::poll(uint16_t expectedNetId, MeshPacket& outPkt, int16_t& outRssi, float& outSnr) {
    stats_.dio1Irqs = gDio1Count;
    if (!initialized_) return false;

    if (state_ == LoraRadioState::TX_IN_PROGRESS) {
        bool timedOut = (millis() - txStartMs_) > 2500;
        if (gDio1Flag || timedOut) {
            gDio1Flag = false;
            int16_t rc = gRadio.finishTransmit();
            stats_.lastTxRc = timedOut ? RADIOLIB_ERR_TX_TIMEOUT : rc;
            if (!timedOut && rc == RADIOLIB_ERR_NONE) {
                ++stats_.txOk;
            } else {
                ++stats_.txFail;
                Serial.printf("[LoRa] TX finish err: rc=%d timeout=%d\n", rc, timedOut ? 1 : 0);
            }
            if (wantRx_) {
                startRxInternal();
            } else {
                sleepAndPowerDownFem();
            }
        }
        return false;
    }

    if (state_ == LoraRadioState::RX_LISTENING && gDio1Flag) {
        gDio1Flag = false;
        uint8_t buf[64];
        size_t len = gRadio.getPacketLength();
        if (len == 0 || len > sizeof(buf)) {
            len = MESH_PACKET_SIZE;
        }
        int16_t rc = gRadio.readData(buf, len);
        stats_.lastRxRc = rc;
        int16_t rssi = static_cast<int16_t>(gRadio.getRSSI());
        float snr = gRadio.getSNR();

        if (wantRx_) {
            gRadio.startReceive();
        } else {
            sleepAndPowerDownFem();
        }

        if (rc == RADIOLIB_ERR_NONE) {
            if (decodeAndValidatePacket(buf, len, expectedNetId, outPkt)) {
                ++stats_.rxOk;
                stats_.lastRssi = rssi;
                stats_.lastSnr = snr;
                stats_.lastRxMs = millis();
                outRssi = rssi;
                outSnr = snr;
                return true;
            } else {
                ++stats_.rxDecodeErr;
                Serial.printf("[LoRa] RX decode/net/crc reject: len=%u rssi=%d snr=%.1f\n",
                              static_cast<unsigned>(len), rssi, snr);
            }
        } else if (rc == RADIOLIB_ERR_CRC_MISMATCH) {
            ++stats_.rxCrcErr;
            Serial.printf("[LoRa] RX CRC mismatch: rssi=%d snr=%.1f\n", rssi, snr);
        } else {
            Serial.printf("[LoRa] RX readData err=%d len=%u\n", rc, static_cast<unsigned>(len));
        }
    }

    return false;
}

bool LoraManager::runHardwareSelfTest(
    float& outNoiseFloorRssi,
    int16_t& outTxResult,
    uint32_t& outTxDurationMs,
    const MeshPacket& testPkt) {
    outNoiseFloorRssi = 0.0f;
    outTxResult = RADIOLIB_ERR_UNKNOWN;
    outTxDurationMs = 0;
    if (!initialized_) return false;

    // 1. RX path & noise floor check
    femPowerRx();
    gRadio.standby();
    gRadio.setDio2AsRfSwitch(true);
    gRadio.startReceive();
    delay(50);
    outNoiseFloorRssi = gRadio.getRSSI(false);

    // 2. Blocking TX path check (tests SPI, TCXO, DIO2 RF switch, GC1109 TX PA, DIO1 IRQ)
    uint8_t wire[MESH_PACKET_SIZE];
    encodePacket(testPkt, wire);

    femPowerTx();
    gRadio.standby();
    gRadio.setDio2AsRfSwitch(true);
    gDio1Flag = false;
    uint32_t t0 = millis();
    outTxResult = gRadio.transmit(wire, MESH_PACKET_SIZE);
    outTxDurationMs = millis() - t0;
    gDio1Flag = false;
    stats_.lastTxRc = outTxResult;

    if (outTxResult == RADIOLIB_ERR_NONE) {
        ++stats_.txOk;
    } else {
        ++stats_.txFail;
    }

    if (wantRx_) {
        startRxInternal();
    } else {
        sleepAndPowerDownFem();
    }
    return (outTxResult == RADIOLIB_ERR_NONE);
}

void LoraManager::sleepAndPowerDownFem() {
    if (initialized_) {
        gRadio.sleep(true);
    }
    femPowerOff();
    state_ = LoraRadioState::IDLE;
}

void LoraManager::deepSleep() {
    if (initialized_) {
        gRadio.sleep(false);  // Cold sleep (~0.6 uA) for full power-off
    }
    femPowerOff();
    gLoraSpi.end();
    pinMode(PIN_LORA_NSS, ANALOG);
    pinMode(PIN_LORA_SCK, ANALOG);
    pinMode(PIN_LORA_MOSI, ANALOG);
    pinMode(PIN_LORA_MISO, ANALOG);
    pinMode(PIN_LORA_RST, ANALOG);
    pinMode(PIN_LORA_BUSY, ANALOG);
    pinMode(PIN_LORA_DIO1, ANALOG);
    wantRx_ = false;
    initialized_ = false;
    state_ = LoraRadioState::IDLE;
}

const char* LoraManager::stateString() const {
    switch (state_) {
        case LoraRadioState::RX_LISTENING:   return "RX_ON";
        case LoraRadioState::TX_IN_PROGRESS: return "TX_FALLBACK";
        case LoraRadioState::IDLE:
        default:                             return "IDLE";
    }
}

}  // namespace kompi
#endif
