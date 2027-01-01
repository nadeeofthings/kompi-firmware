#include <Arduino.h>
#include <NimBLEDevice.h>
#include <cstring>
#include <esp_mac.h>
#include <esp_sleep.h>
#include "driver/gpio.h"
#include "driver/rtc_io.h"

#include "ble_gatt_phone.h"
#include "ble_mesh.h"
#include "board_pins.h"
#include "config.h"
#include "display_ui.h"
#include "gps_manager.h"
#include "lora_manager.h"
#include "ota_manager.h"
#include "power_battery.h"
#include "protocol.h"
#include "status_led.h"
#include "storage.h"
#include "tracker_engine.h"

namespace {

kompi::StorageManager gStorage;
kompi::PowerBattery   gPower;
kompi::GpsManager     gGps;
kompi::LoraManager    gLora;
kompi::BleGattPhone   gPhoneGatt;
kompi::BleMeshManager gBleMesh;
kompi::DisplayUi      gDisplay;
kompi::TrackerEngine  gEngine;
kompi::OtaManager     gOta;
kompi::StatusLed      gStatusLed;

uint32_t gLastBatteryMs   = 0;
uint32_t gLastOledMs      = 0;
uint32_t gLastHoldUiMs    = 0;
uint32_t gLastOtaUiMs     = 0;
uint8_t  gLastOtaUiPct    = 255;
uint32_t gLastHeartbeatMs = 0;
uint32_t gLastDiagPushMs  = 0;
bool     gVerboseDebug    = true;
bool     gPrevSlaveLora   = false;
bool     gPrevMasterLora  = false;
bool     gPrevPhoneConn   = false;
bool     gPrevOtaActive   = false;
bool     gPowerOffScheduled = false;
uint32_t gPowerOffAtMs      = 0;
String   gCliLine;

void releaseDeepSleepPinHolds() {
    gpio_deep_sleep_hold_dis();
    rtc_gpio_deinit(static_cast<gpio_num_t>(PIN_USER_BTN));

    const int holdPins[] = {
        PIN_LORA_FEM_PWR,
        PIN_LORA_FEM_EN,
        PIN_LORA_FEM_CTX,
        PIN_VEXT_CTRL,
        PIN_ADC_CTRL,
        PIN_STATUS_LED,
#if defined(PIN_TFT_BL)
        PIN_TFT_BL,
#endif
#if !defined(KOMPI_VGNSS_SHARED_VEXT)
        PIN_VGNSS_CTRL,
#endif
    };
    for (int pin : holdPins) {
        if (rtc_gpio_is_valid_gpio(static_cast<gpio_num_t>(pin))) {
            rtc_gpio_hold_dis(static_cast<gpio_num_t>(pin));
        }
    }
}

void enterDeepSleepNow(bool fromMinimalWake) {
    if (!fromMinimalWake) {
        NimBLEDevice::deinit(true);
        gLora.deepSleep();
        Serial1.end();
        pinMode(PIN_GPS_RX, INPUT);
        pinMode(PIN_GPS_TX, OUTPUT);
        digitalWrite(PIN_GPS_TX, LOW);
        pinMode(PIN_GPS_RST, OUTPUT);
        digitalWrite(PIN_GPS_RST, LOW);
    }

    gDisplay.powerDownForSleep();

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

#if defined(KOMPI_ADC_USE_PULLUP)
    pinMode(PIN_ADC_CTRL, INPUT_PULLDOWN);
#else
    pinMode(PIN_ADC_CTRL, OUTPUT);
    digitalWrite(PIN_ADC_CTRL, LOW);
#endif

    pinMode(PIN_VEXT_CTRL, OUTPUT);
    digitalWrite(PIN_VEXT_CTRL, KOMPI_VEXT_OFF_LEVEL);
#if !defined(KOMPI_VGNSS_SHARED_VEXT)
    pinMode(PIN_VGNSS_CTRL, OUTPUT);
    digitalWrite(PIN_VGNSS_CTRL, HIGH);
#endif

    // Wait until USER button is released so active-LOW ext0 wakeup won't re-fire immediately
    pinMode(PIN_USER_BTN, INPUT_PULLUP);
    uint32_t releaseWaitStart = millis();
    while (digitalRead(PIN_USER_BTN) == LOW && (millis() - releaseWaitStart) < 10000UL) {
        delay(20);
    }
    delay(50);

    const int holdPins[] = {
        PIN_VEXT_CTRL,
        PIN_LORA_FEM_PWR,
        PIN_LORA_FEM_EN,
        PIN_LORA_FEM_CTX,
        PIN_STATUS_LED,
        PIN_ADC_CTRL,
#if defined(PIN_TFT_BL)
        PIN_TFT_BL,
#endif
#if !defined(KOMPI_VGNSS_SHARED_VEXT)
        PIN_VGNSS_CTRL,
#endif
    };
    for (int pin : holdPins) {
        if (rtc_gpio_is_valid_gpio(static_cast<gpio_num_t>(pin))) {
            rtc_gpio_hold_en(static_cast<gpio_num_t>(pin));
        }
    }
    gpio_deep_sleep_hold_en();

    const gpio_num_t wakePin = static_cast<gpio_num_t>(PIN_USER_BTN);
    rtc_gpio_init(wakePin);
    rtc_gpio_set_direction(wakePin, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en(wakePin);
    rtc_gpio_pulldown_dis(wakePin);
    esp_sleep_enable_ext0_wakeup(wakePin, 0);

    Serial.flush();
    delay(20);
    esp_deep_sleep_start();
}

void schedulePowerOff(uint32_t delayMs, const char* title, const char* subtitle) {
    gPowerOffScheduled = true;
    gPowerOffAtMs = millis() + delayMs;
    gDisplay.renderShutdownNotice(title, subtitle);
}

void runWakeHoldGuard() {
    pinMode(PIN_USER_BTN, INPUT_PULLUP);
    if (esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_EXT0) {
        return;
    }

    delay(15);
    if (digitalRead(PIN_USER_BTN) != LOW) {
        enterDeepSleepNow(true);
    }

    pinMode(PIN_VEXT_CTRL, OUTPUT);
    digitalWrite(PIN_VEXT_CTRL, KOMPI_VEXT_ON_LEVEL);
    delay(60);
    gDisplay.initPanelOnly();

    uint32_t t0 = millis();
    while (true) {
        if (digitalRead(PIN_USER_BTN) != LOW) {
            enterDeepSleepNow(true);
        }
        uint32_t elapsed = millis() - t0;
        if (elapsed >= KOMPI_WAKE_HOLD_MS) {
            break;
        }
        uint8_t pct = static_cast<uint8_t>((elapsed * 100UL) / KOMPI_WAKE_HOLD_MS);
        gDisplay.renderHoldProgress("POWERING ON", "Keep holding...", pct, 0, true);
        delay(25);
    }

    gDisplay.renderHoldProgress("POWERING ON", "Starting...", 100, 0, true);
    gDisplay.ignoreUntilButtonRelease();
}

kompi::DiagnosticsCounters collectDiagCounters(uint32_t nowMs) {
    kompi::GpsFix fix = gGps.currentFix();
    kompi::GpsStats gpsSt = gGps.stats();
    kompi::BatteryStatus bat = gPower.lastBattery();
    kompi::BleMeshStats bleSt = gBleMesh.stats();
    kompi::LoraStats loraSt = gLora.stats();

    kompi::DiagnosticsCounters c{};
    c.uptimeS = nowMs / 1000UL;
    c.freeHeapKb = ESP.getFreeHeap() / 1024U;
    c.loraStateStr = gLora.stateString();
    c.vbatMv = bat.vbatMv;
    c.batteryPct = bat.percent;
    c.gps = fix;
    c.gpsBytes = gpsSt.rxBytes;
    c.gpsCrcErr = gpsSt.failedChecksums;
    c.bleAdv = bleSt.totalAdvSeen;
    c.bleTx = bleSt.meshTxBursts;
    c.bleRx = bleSt.meshRxValid;
    c.bleBad = bleSt.meshRxInvalid;
    c.loraTxOk = loraSt.txOk;
    c.loraTxFail = loraSt.txFail;
    c.loraLastTxRc = loraSt.lastTxRc;
    c.loraRxOk = loraSt.rxOk;
    c.loraRxCrc = loraSt.rxCrcErr;
    c.loraRxBad = loraSt.rxDecodeErr;
    c.loraDio1 = loraSt.dio1Irqs;
    c.loraLastRssi = loraSt.lastRssi;
    c.loraLastSnr = loraSt.lastSnr;
    c.bleMtu = gPhoneGatt.negotiatedMtu();
    return c;
}

void pushInfoAndDiag(uint32_t nowMs, bool pushDiag, bool notifyInfo = true) {
    kompi::DiagnosticsCounters c = collectDiagCounters(nowMs);
    std::string infoJson;
    gEngine.serializeDeviceInfoJson(KOMPI_FW_VERSION, gBleMesh.deviceName(), c, infoJson);
    gPhoneGatt.updateDeviceInfoSnapshot(infoJson, notifyInfo);

    if (pushDiag) {
        std::string diagJson;
        gEngine.serializeDiagnosticsJson(nowMs, c, diagJson);
        gPhoneGatt.notifyDiagnosticsJson(diagJson);
    }
}

void applyConfigChange(const kompi::TrackerConfig& nextCfg, uint32_t nowMs) {
    gStorage.saveConfig(nextCfg);
    gEngine.setConfig(nextCfg, nowMs);
    gLora.reconfigure(nextCfg.loraFreqHz, nextCfg.loraTxPowerDbm);
    gPhoneGatt.updateConfigSnapshot(nextCfg);

    kompi::GpsFix fix = gGps.currentFix();
    kompi::BatteryStatus bat = gPower.lastBattery();
    kompi::PeerCounts counts = gEngine.peerCounts();
    gBleMesh.updateAdvertisementMeta(
        nextCfg.role,
        bat.percent,
        counts.totalActive,
        fix.valid,
        gLora.state() != kompi::LoraRadioState::IDLE);

    pushInfoAndDiag(nowMs, true);

    Serial.printf("[CFG] role=%s net=%04X interval=%lu region=%s lora_mode=%s tx=%d dBm freq=%lu Hz\n",
                  (nextCfg.role == kompi::DeviceRole::MASTER) ? "MASTER" : "SLAVE",
                  nextCfg.netId,
                  static_cast<unsigned long>(nextCfg.reportIntervalMs),
                  kompi::TrackerEngine::loraRegionString(nextCfg.loraRegion),
                  kompi::TrackerEngine::loraModeString(nextCfg.loraMode),
                  nextCfg.loraTxPowerDbm,
                  static_cast<unsigned long>(nextCfg.loraFreqHz));
}

void broadcastFleetLoraMode(kompi::LoraModeConfig mode, uint32_t nowMs) {
    kompi::TrackerConfig cfg = gEngine.config();
    cfg.loraMode = mode;
    applyConfigChange(cfg, nowMs);

    kompi::MeshPacket ctrl = gEngine.buildControlPacket(
        kompi::CTRL_CMD_SET_LORA_MODE,
        static_cast<uint8_t>(mode),
        KOMPI_MESH_MAX_TTL,
        nowMs);
    // Send over BLE Mesh (twice spaced slightly for reliability) AND over LoRa for out-of-range nodes
    gBleMesh.enqueueMeshTx(ctrl, 0);
    gBleMesh.enqueueMeshTx(ctrl, 250);
    gLora.transmitPacket(ctrl);
    Serial.printf("[CTRL] Broadcast fleet lora_mode=%s (seq=%u)\n",
                  kompi::TrackerEngine::loraModeString(mode), ctrl.seq);
}

void broadcastFleetLoraRegion(kompi::LoraRegion region, uint32_t nowMs) {
    kompi::MeshPacket ctrl = gEngine.buildControlPacket(
        kompi::CTRL_CMD_SET_LORA_REGION,
        static_cast<uint8_t>(region),
        KOMPI_MESH_MAX_TTL,
        nowMs);
    // Send over BLE Mesh and current-region LoRa BEFORE retuning local radio
    gBleMesh.enqueueMeshTx(ctrl, 0);
    gBleMesh.enqueueMeshTx(ctrl, 250);
    gLora.transmitPacket(ctrl);

    kompi::TrackerConfig cfg = gEngine.config();
    cfg.loraRegion = region;
    cfg.loraFreqHz = kompi::TrackerEngine::defaultFreqForRegion(region);
    kompi::TrackerEngine::sanitizeLoraConfig(cfg);
    applyConfigChange(cfg, nowMs);

    Serial.printf("[CTRL] Broadcast fleet lora_region=%s freq=%lu Hz (seq=%u)\n",
                  kompi::TrackerEngine::loraRegionString(region),
                  static_cast<unsigned long>(cfg.loraFreqHz),
                  ctrl.seq);
}

void broadcastFleetPowerOff(uint32_t nowMs) {
    kompi::MeshPacket ctrl = gEngine.buildControlPacket(
        kompi::CTRL_CMD_POWER_OFF,
        0,
        KOMPI_MESH_MAX_TTL,
        nowMs);
    gBleMesh.enqueueMeshTx(ctrl, 0);
    gBleMesh.enqueueMeshTx(ctrl, 250);
    gLora.transmitPacket(ctrl);
    Serial.printf("[CTRL] Broadcast fleet power_off (seq=%u)\n", ctrl.seq);
    schedulePowerOff(900UL, "FLEET SHUTDOWN", "Sending OFF...");
}

void triggerLoraTxSelfTest() {
    kompi::MeshPacket testPkt{};
    testPkt.magic_ver = kompi::PKT_MAGIC_TELEMETRY;
    testPkt.setTtl(0);
    testPkt.setFlags(
        gEngine.config().role == kompi::DeviceRole::MASTER,
        gGps.currentFix().valid,
        true);
    std::memcpy(testPkt.node_id, gEngine.selfMac(), 6);
    testPkt.battery = gPower.lastBattery().percent;
    testPkt.net_id = gEngine.config().netId;

    float noise = 0.0f;
    int16_t rc = 0;
    uint32_t dur = 0;
    bool ok = gLora.runHardwareSelfTest(noise, rc, dur, testPkt);
    Serial.printf("[LORA-TEST] %s noise=%.1fdBm rc=%d dur=%lums\n",
                  ok ? "PASS" : "FAIL", noise, rc, static_cast<unsigned long>(dur));
}

void runHardwareDiagnostics() {
    Serial.println("\n================ KOMPI HARDWARE DIAGNOSTICS ================");
    Serial.printf("[BOARD] %s (%s)\n", KOMPI_BOARD_NAME, KOMPI_BOARD_ID);
    Serial.printf("[MCU]   Chip=%s Rev=%d Cores=%d CPU=%uMHz\n",
                  ESP.getChipModel(), ESP.getChipRevision(),
                  ESP.getChipCores(), ESP.getCpuFreqMHz());
    Serial.printf("[MEM]   Flash=%uMB PSRAM=%uKB (free %uKB) Heap=%u/%uKB\n",
                  ESP.getFlashChipSize() / (1024U * 1024U),
                  ESP.getPsramSize() / 1024U,
                  ESP.getFreePsram() / 1024U,
                  ESP.getFreeHeap() / 1024U,
                  ESP.getHeapSize() / 1024U);

    kompi::BatteryStatus bat = gPower.sampleBattery();
#if defined(KOMPI_BOARD_TRACKER_V2)
    Serial.printf("[PWR]   VBAT=%umV (%u%%) Vext(GPIO%d)=ON\n",
                  bat.vbatMv, bat.percent, PIN_VEXT_CTRL);
    Serial.printf("[TFT]   ST7735S 160x80 SPI(FSPI CS=%d RST=%d DC=%d SCK=%d MOSI=%d BL=%d): %s\n",
                  PIN_TFT_CS, PIN_TFT_RST, PIN_TFT_DC, PIN_TFT_SCLK, PIN_TFT_MOSI, PIN_TFT_BL,
                  gDisplay.isScreenOn() ? "ON" : "SLEEP");
#else
    Serial.printf("[PWR]   VBAT=%umV (%u%%) Vext=ON VGNSS=ON\n",
                  bat.vbatMv, bat.percent);

    uint8_t i2cFound = 0;
    gDisplay.scanI2c(i2cFound);
    Serial.printf("[OLED]  SSD1315 I2C@0x3C (SDA=%d,SCL=%d,RST=%d): %s (err=%u, scan=0x%02X)\n",
                  PIN_OLED_SDA, PIN_OLED_SCL, PIN_OLED_RST,
                  gDisplay.isDetected() ? "OK (ACK)" : "NOT PRESENT (NACK)",
                  gDisplay.lastProbeError(),
                  i2cFound);
#endif

    kompi::GpsFix fix = gGps.currentFix();
    kompi::GpsStats gpsSt = gGps.stats();
    uint32_t gpsAgeMs = (gpsSt.rxBytes > 0) ? (millis() - gpsSt.lastByteMs) : 0;
    char altStr[20];
    if (fix.altValid) {
        snprintf(altStr, sizeof(altStr), "%.1fm", fix.altM);
    } else {
        snprintf(altStr, sizeof(altStr), "N/A");
    }
    Serial.printf("[GPS]   %s UART1(RX=%d,TX=%d @%d) rxBytes=%lu lastByteAge=%lums fix=%s sats=%u alt=%s ch=%lu okSentences=%lu badCrc=%lu\n",
#if defined(KOMPI_BOARD_TRACKER_V2)
                  "UC6580",
#else
                  "NEO-6M",
#endif
                  PIN_GPS_RX, PIN_GPS_TX, KOMPI_GPS_BAUD,
                  static_cast<unsigned long>(gpsSt.rxBytes),
                  static_cast<unsigned long>(gpsAgeMs),
                  fix.valid ? "YES" : "NO",
                  static_cast<unsigned>(fix.sats),
                  altStr,
                  static_cast<unsigned long>(gpsSt.charsProcessed),
                  static_cast<unsigned long>(gpsSt.sentencesWithFix),
                  static_cast<unsigned long>(gpsSt.failedChecksums));
    if (gpsSt.lastNmea[0] != '\0') {
        Serial.printf("[GPS]   Last NMEA: %s\n", gpsSt.lastNmea);
    } else {
        Serial.println("[GPS]   Last NMEA: <none received yet>");
    }

    kompi::BleMeshStats bleSt = gBleMesh.stats();
    Serial.printf("[BLE]   Name=%s advSeen=%lu kompiPkt=%lu txBursts=%lu rxValid=%lu rxBad=%lu lastRssi=%ddBm phone=%s\n",
                  gBleMesh.deviceName(),
                  static_cast<unsigned long>(bleSt.totalAdvSeen),
                  static_cast<unsigned long>(bleSt.kompiMfgSeen),
                  static_cast<unsigned long>(bleSt.meshTxBursts),
                  static_cast<unsigned long>(bleSt.meshRxValid),
                  static_cast<unsigned long>(bleSt.meshRxInvalid),
                  bleSt.lastAnyRssi,
                  gPhoneGatt.isPhoneConnected() ? "CONNECTED" : "IDLE");

    digitalWrite(PIN_STATUS_LED, HIGH);
    delay(60);
    digitalWrite(PIN_STATUS_LED, LOW);
    Serial.printf("[IO]    USER_BTN(GPIO%d)=%s LED(GPIO%d)=PULSE_OK\n",
                  PIN_USER_BTN, (digitalRead(PIN_USER_BTN) == LOW) ? "PRESSED" : "RELEASED",
                  PIN_STATUS_LED);

    triggerLoraTxSelfTest();
    kompi::LoraStats loraSt = gLora.stats();
#ifdef USE_KCT8103L_PA
    const char* femName = "KCT8103L";
#else
    const char* femName = "GC1109";
#endif
    Serial.printf("[LORA]  SX1262+%s init=%s region=%s freq=%.3fMHz tx=%ddBm txOk=%lu txFail=%lu lastTxRc=%d rxOk=%lu rxCrc=%lu rxBad=%lu dio1=%lu\n",
                  femName,
                  loraSt.initialized ? "OK" : "FAIL",
                  kompi::TrackerEngine::loraRegionString(gEngine.config().loraRegion),
                  static_cast<double>(gEngine.config().loraFreqHz) / 1e6,
                  static_cast<int>(gEngine.config().loraTxPowerDbm),
                  static_cast<unsigned long>(loraSt.txOk),
                  static_cast<unsigned long>(loraSt.txFail),
                  static_cast<int>(loraSt.lastTxRc),
                  static_cast<unsigned long>(loraSt.rxOk),
                  static_cast<unsigned long>(loraSt.rxCrcErr),
                  static_cast<unsigned long>(loraSt.rxDecodeErr),
                  static_cast<unsigned long>(loraSt.dio1Irqs));
    Serial.println("============================================================\n");
}

void handleSerialCli(uint32_t nowMs) {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c != '\n') {
            if (gCliLine.length() < 96) gCliLine += c;
            continue;
        }

        gCliLine.trim();
        if (gCliLine.length() == 0) continue;

        if (gCliLine == "help") {
            Serial.println("Commands: diag | status | json | role master|slave | region au915|eu868|us915 | region all au915|eu868|us915 | lora auto|on|only | lora all auto|on|only | lora txtest | poweroff | poweroff all | debug on|off | gps raw on|off | net <hex4>");
        } else if (gCliLine == "diag") {
            runHardwareDiagnostics();
        } else if (gCliLine == "status") {
            kompi::DiagnosticsCounters c = collectDiagCounters(nowMs);
            std::string info;
            gEngine.serializeDeviceInfoJson(KOMPI_FW_VERSION, gBleMesh.deviceName(), c, info);
            Serial.println(info.c_str());
        } else if (gCliLine == "json") {
            std::string fleet;
            gEngine.serializeFleetJson(fleet);
            Serial.println(fleet.c_str());
        } else if (gCliLine == "role master") {
            kompi::TrackerConfig cfg = gEngine.config();
            cfg.role = kompi::DeviceRole::MASTER;
            applyConfigChange(cfg, nowMs);
        } else if (gCliLine == "role slave") {
            kompi::TrackerConfig cfg = gEngine.config();
            cfg.role = kompi::DeviceRole::SLAVE;
            applyConfigChange(cfg, nowMs);
        } else if (gCliLine == "lora auto") {
            kompi::TrackerConfig cfg = gEngine.config();
            cfg.loraMode = kompi::LoraModeConfig::AUTO;
            applyConfigChange(cfg, nowMs);
        } else if (gCliLine == "lora on") {
            kompi::TrackerConfig cfg = gEngine.config();
            cfg.loraMode = kompi::LoraModeConfig::FORCE_ON;
            applyConfigChange(cfg, nowMs);
        } else if (gCliLine == "lora only") {
            kompi::TrackerConfig cfg = gEngine.config();
            cfg.loraMode = kompi::LoraModeConfig::LORA_ONLY;
            applyConfigChange(cfg, nowMs);
        } else if (gCliLine == "lora all auto") {
            broadcastFleetLoraMode(kompi::LoraModeConfig::AUTO, nowMs);
        } else if (gCliLine == "lora all on") {
            broadcastFleetLoraMode(kompi::LoraModeConfig::FORCE_ON, nowMs);
        } else if (gCliLine == "lora all only") {
            broadcastFleetLoraMode(kompi::LoraModeConfig::LORA_ONLY, nowMs);
        } else if (gCliLine.startsWith("region all ")) {
            String regStr = gCliLine.substring(11);
            regStr.trim();
            kompi::LoraRegion reg = kompi::LoraRegion::AU915;
            if (kompi::TrackerEngine::parseLoraRegionString(regStr.c_str(), reg)) {
                broadcastFleetLoraRegion(reg, nowMs);
            } else {
                Serial.println("Invalid region (use au915 | eu868 | us915)");
            }
        } else if (gCliLine.startsWith("region ")) {
            String regStr = gCliLine.substring(7);
            regStr.trim();
            kompi::LoraRegion reg = kompi::LoraRegion::AU915;
            if (kompi::TrackerEngine::parseLoraRegionString(regStr.c_str(), reg)) {
                kompi::TrackerConfig cfg = gEngine.config();
                cfg.loraRegion = reg;
                cfg.loraFreqHz = kompi::TrackerEngine::defaultFreqForRegion(reg);
                kompi::TrackerEngine::sanitizeLoraConfig(cfg);
                applyConfigChange(cfg, nowMs);
            } else {
                Serial.println("Invalid region (use au915 | eu868 | us915)");
            }
        } else if (gCliLine == "lora txtest") {
            triggerLoraTxSelfTest();
        } else if (gCliLine == "poweroff") {
            schedulePowerOff(200UL, "POWERING OFF", "CLI shutdown");
        } else if (gCliLine == "poweroff all") {
            broadcastFleetPowerOff(nowMs);
        } else if (gCliLine == "debug on") {
            gVerboseDebug = true;
            Serial.println("[DBG] Verbose logging ON");
        } else if (gCliLine == "debug off") {
            gVerboseDebug = false;
            Serial.println("[DBG] Verbose logging OFF");
        } else if (gCliLine == "gps raw on") {
            gGps.setRawEcho(true);
            Serial.println("[GPS] Raw NMEA echo ON");
        } else if (gCliLine == "gps raw off") {
            gGps.setRawEcho(false);
            Serial.println("[GPS] Raw NMEA echo OFF");
        } else if (gCliLine.startsWith("net ")) {
            uint32_t nid = strtoul(gCliLine.substring(4).c_str(), nullptr, 16);
            if (nid >= 1 && nid <= 0xFFFF) {
                kompi::TrackerConfig cfg = gEngine.config();
                cfg.netId = static_cast<uint16_t>(nid);
                applyConfigChange(cfg, nowMs);
            } else {
                Serial.println("Invalid net_id (use 0001..FFFF)");
            }
        } else {
            Serial.printf("Unknown command: %s (type 'help')\n", gCliLine.c_str());
        }
        gCliLine = "";
    }
}

}  // namespace

void setup() {
    releaseDeepSleepPinHolds();
    runWakeHoldGuard();

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== Kompi " KOMPI_BOARD_NAME " Firmware v" KOMPI_FW_VERSION " ===");

    gPower.init();
    kompi::BatteryStatus bootBat = gPower.lastBattery();
    gStatusLed.updateBattery(bootBat.percent, bootBat.vbatMv);
    gGps.init();
    gDisplay.init();

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_BT);

    kompi::TrackerConfig cfg = gStorage.loadConfig();
    uint32_t nowMs = millis();
    gEngine.init(mac, cfg, nowMs);

    bool loraInitOk = gLora.init(cfg.loraFreqHz, cfg.loraTxPowerDbm);
    gOta.init(
        [](const std::string& statusJson) {
            gPhoneGatt.notifyOtaStatus(statusJson);
        },
        [](bool active) {
            gPrevOtaActive = active;
            gBleMesh.setOtaMode(active);
            if (active) {
                gLora.setRxEnabled(false);
                gPrevMasterLora = false;
                gPrevSlaveLora = false;
            }
        });
    gBleMesh.init(gEngine.selfShortSuffix(), cfg, &gPhoneGatt, &gOta);

    pushInfoAndDiag(nowMs, false);

    Serial.printf("[BOOT] ID=%s Name=%s Role=%s Net=%04X Region=%s Freq=%.3fMHz\n",
                  gEngine.selfIdHex(),
                  gBleMesh.deviceName(),
                  (cfg.role == kompi::DeviceRole::MASTER) ? "MASTER" : "SLAVE",
                  cfg.netId,
                  kompi::TrackerEngine::loraRegionString(cfg.loraRegion),
                  static_cast<double>(cfg.loraFreqHz) / 1e6);
    Serial.printf("[BOOT] Flash=%uMB PSRAM=%uKB Display=%s VBAT=%umV(%u%%) LoRa=%s\n",
                  ESP.getFlashChipSize() / (1024U * 1024U),
                  ESP.getPsramSize() / 1024U,
#if defined(KOMPI_BOARD_TRACKER_V2)
                  "TFT_160x80",
#else
                  gDisplay.isDetected() ? "OLED_OK" : "NONE",
#endif
                  bootBat.vbatMv,
                  bootBat.percent,
                  loraInitOk ? "OK" : "FAIL");
    Serial.println("[BOOT] Type 'help' or 'diag' for full hardware diagnostics.");
}

void loop() {
    uint32_t nowMs = millis();

    handleSerialCli(nowMs);
    gOta.poll(nowMs);

    if (gPowerOffScheduled && static_cast<int32_t>(nowMs - gPowerOffAtMs) >= 0) {
        Serial.println("[PWR] Entering deep sleep (hold USER 1.5s to wake)...");
        enterDeepSleepNow(false);
    }

    if (gOta.shouldReboot(nowMs)) {
        Serial.println("[OTA] Rebooting into new firmware...");
        delay(50);
        ESP.restart();
    }

    bool otaActive = gOta.isActive();
    if (otaActive != gPrevOtaActive) {
        gPrevOtaActive = otaActive;
        gBleMesh.setOtaMode(otaActive);
        if (otaActive) {
            gLora.setRxEnabled(false);
            gPrevMasterLora = false;
            gPrevSlaveLora = false;
        }
    }

    if (otaActive) {
        digitalWrite(
            PIN_STATUS_LED,
            gStatusLed.evaluate(nowMs, kompi::LedLinkState::NO_SIGNAL, true) ? HIGH : LOW);
        uint8_t pct = gOta.progressPct();
        if (pct != gLastOtaUiPct || (nowMs - gLastOtaUiMs) >= 250UL) {
            gLastOtaUiPct = pct;
            gLastOtaUiMs = nowMs;
            gDisplay.renderOta(pct, gOta.receivedBytes(), gOta.totalSize());
        }
        delay(1);
        return;
    }
    gLastOtaUiPct = 255;

    gGps.poll();
    if (!gDisplay.isPowerOffHoldActive() && !gPowerOffScheduled) {
        gDisplay.tick(nowMs);
    }

    if (!gPowerOffScheduled) {
        kompi::ButtonEvent btn = gDisplay.pollButton(nowMs);
        if (btn == kompi::ButtonEvent::SHORT_PRESS) {
            gDisplay.toggleScreen(nowMs);
            if (gVerboseDebug) Serial.printf("[UI] Button short press -> Display %s\n", gDisplay.isScreenOn() ? "ON" : "SLEEP");
        } else if (btn == kompi::ButtonEvent::POWER_OFF_CONFIRMED) {
            gDisplay.renderShutdownNotice("SHUTTING DOWN", "Release button");
            Serial.println("[PWR] Long-press confirmed -> entering deep sleep (hold USER 1.5s to wake)");
            enterDeepSleepNow(false);
        } else if (btn == kompi::ButtonEvent::POWER_OFF_CANCELLED) {
            gDisplay.wakeScreen(nowMs);
            gLastOledMs = 0;  // Force immediate normal status redraw
        } else if (gDisplay.isPowerOffHoldActive() && (nowMs - gLastHoldUiMs) >= 35UL) {
            gLastHoldUiMs = nowMs;
            uint32_t heldMs = gDisplay.powerOffHoldElapsedMs(nowMs);
            uint32_t span = (KOMPI_BTN_POWER_OFF_MS > KOMPI_BTN_HOLD_ANIM_START_MS)
                                ? (KOMPI_BTN_POWER_OFF_MS - KOMPI_BTN_HOLD_ANIM_START_MS)
                                : 1UL;
            uint32_t progMs = (heldMs > KOMPI_BTN_HOLD_ANIM_START_MS)
                                  ? (heldMs - KOMPI_BTN_HOLD_ANIM_START_MS)
                                  : 0UL;
            uint8_t pct = static_cast<uint8_t>((progMs * 100UL) / span);
            if (pct > 100) pct = 100;
            uint32_t remMs = (heldMs < KOMPI_BTN_POWER_OFF_MS) ? (KOMPI_BTN_POWER_OFF_MS - heldMs) : 0UL;
            uint8_t countdownSec = static_cast<uint8_t>((remMs + 999UL) / 1000UL);
            if (countdownSec > 3) countdownSec = 3;
            gDisplay.renderHoldProgress("POWERING OFF", "Release to cancel", pct, countdownSec, false);
        }
    }

    kompi::PhoneConfigUpdate upd = gPhoneGatt.consumePendingUpdate();
    if (upd.hasEpochSeed) {
        gGps.seedEpochMs(upd.epochSeedMs);
        if (gVerboseDebug) Serial.printf("[TIME] Seeded RTC from phone: %llu ms\n", upd.epochSeedMs);
    }
    if (upd.broadcastPowerOff) {
        broadcastFleetPowerOff(nowMs);
    } else if (upd.requestPowerOff) {
        schedulePowerOff(350UL, "POWERING OFF", "Remote shutdown");
    } else if (upd.broadcastLoraRegion) {
        broadcastFleetLoraRegion(upd.broadcastRegion, nowMs);
    } else if (upd.broadcastLoraMode) {
        broadcastFleetLoraMode(upd.broadcastMode, nowMs);
    } else if (upd.hasUpdate) {
        applyConfigChange(upd.newConfig, nowMs);
    }
    if (upd.requestLoraTxTest) {
        triggerLoraTxSelfTest();
        pushInfoAndDiag(nowMs, true);
    }
    if (upd.requestSnapshot && gEngine.config().role == kompi::DeviceRole::MASTER) {
        std::string fleetJson;
        gEngine.serializeFleetJson(fleetJson);
        gPhoneGatt.notifyTelemetryJson(fleetJson);
        if (gVerboseDebug) Serial.printf("[PHONE] Sent on-demand snapshot (%u B)\n", static_cast<unsigned>(fleetJson.size()));
    }
    if (upd.requestDiag) {
        pushInfoAndDiag(nowMs, true);
    }
    if (upd.requestReboot) {
        Serial.println("[SYS] Reboot requested via BLE");
        delay(250);
        ESP.restart();
    }

    bool phoneConn = gPhoneGatt.isPhoneConnected();
    if (phoneConn != gPrevPhoneConn) {
        gPrevPhoneConn = phoneConn;
        if (gVerboseDebug) {
            Serial.printf("[PHONE] %s (MTU=%u)\n",
                          phoneConn ? "Connected" : "Disconnected",
                          gPhoneGatt.negotiatedMtu());
        }
    }

    if ((nowMs - gLastBatteryMs) >= KOMPI_BATTERY_SAMPLE_MS) {
        gLastBatteryMs = nowMs;
        kompi::BatteryStatus sampled = gPower.sampleBattery();
        gStatusLed.updateBattery(sampled.percent, sampled.vbatMv);
    }

    kompi::BleRxItem bleItem;
    while (gBleMesh.popRxPacket(gEngine.config().netId, bleItem)) {
        kompi::RxAction act = gEngine.onRxBlePacket(bleItem.pkt, bleItem.rssi, nowMs);
        if (act.controlApplied || act.regionApplied) {
            applyConfigChange(gEngine.config(), nowMs);
            if (act.controlApplied) {
                Serial.printf("[CTRL-RX] BLE control applied lora_mode=%s\n",
                              kompi::TrackerEngine::loraModeString(act.newLoraMode));
            }
            if (act.regionApplied) {
                Serial.printf("[CTRL-RX] BLE control applied lora_region=%s freq=%lu Hz\n",
                              kompi::TrackerEngine::loraRegionString(act.newLoraRegion),
                              static_cast<unsigned long>(gEngine.config().loraFreqHz));
            }
        }
        if (act.powerOffApplied && !gPowerOffScheduled) {
            Serial.println("[CTRL-RX] BLE power_off received -> sleeping after relay");
            schedulePowerOff(500UL, "FLEET SHUTDOWN", "Powering off...");
        }
        if (gVerboseDebug) {
            char suf[5];
            kompi::macToShortSuffix(bleItem.pkt.node_id, suf);
            Serial.printf("[BLE-RX] from=%s seq=%u ttl=%u rssi=%d type=0x%02X master=%d loraFlag=%d relay=%d\n",
                          suf, bleItem.pkt.seq, bleItem.pkt.ttl(), bleItem.rssi,
                          bleItem.pkt.magic_ver,
                          bleItem.pkt.isMaster() ? 1 : 0,
                          bleItem.pkt.isViaLora() ? 1 : 0,
                          act.shouldRelay ? 1 : 0);
        }
        if (act.shouldRelay) {
            uint32_t jitter = random(KOMPI_BLE_RELAY_JITTER_MIN_MS, KOMPI_BLE_RELAY_JITTER_MAX_MS + 1);
            gBleMesh.enqueueMeshTx(act.relayPkt, jitter);
        }
    }

    kompi::MeshPacket loraPkt{};
    int16_t loraRssi = 0;
    float loraSnr = 0.0f;
    if (gLora.poll(gEngine.config().netId, loraPkt, loraRssi, loraSnr)) {
        kompi::RxAction act = gEngine.onRxLoraPacket(loraPkt, loraRssi, loraSnr, nowMs);
        if (act.controlApplied || act.regionApplied) {
            applyConfigChange(gEngine.config(), nowMs);
            if (act.controlApplied) {
                Serial.printf("[CTRL-RX] LoRa control applied lora_mode=%s\n",
                              kompi::TrackerEngine::loraModeString(act.newLoraMode));
            }
            if (act.regionApplied) {
                Serial.printf("[CTRL-RX] LoRa control applied lora_region=%s freq=%lu Hz\n",
                              kompi::TrackerEngine::loraRegionString(act.newLoraRegion),
                              static_cast<unsigned long>(gEngine.config().loraFreqHz));
            }
        }
        if (act.powerOffApplied && !gPowerOffScheduled) {
            Serial.println("[CTRL-RX] LoRa power_off received -> sleeping after relay");
            schedulePowerOff(500UL, "FLEET SHUTDOWN", "Powering off...");
        }
        if (gVerboseDebug) {
            char suf[5];
            kompi::macToShortSuffix(loraPkt.node_id, suf);
            Serial.printf("[LORA-RX] from=%s seq=%u rssi=%d snr=%.1f type=0x%02X relayToBle=%d\n",
                          suf, loraPkt.seq, loraRssi, loraSnr, loraPkt.magic_ver,
                          act.shouldRelay ? 1 : 0);
        }
        if (act.shouldRelay) {
            uint32_t jitter = random(KOMPI_BLE_RELAY_JITTER_MIN_MS, KOMPI_BLE_RELAY_JITTER_MAX_MS + 1);
            gBleMesh.enqueueMeshTx(act.relayPkt, jitter);
        }
    }

    kompi::GpsFix selfFix = gGps.currentFix();
    kompi::BatteryStatus bat = gPower.lastBattery();
    uint32_t loraJitter = random(0, KOMPI_LORA_TX_JITTER_MS + 1);
    kompi::EngineTickActions actions = gEngine.tick(nowMs, selfFix, bat.percent, loraJitter);

    if (actions.sendBleSelf) {
        gBleMesh.enqueueMeshTx(actions.bleSelfPkt, 0);
        if (gVerboseDebug) {
            Serial.printf("[BLE-TX] seq=%u ttl=%u master=%d gps=%d bat=%u%%\n",
                          actions.bleSelfPkt.seq,
                          actions.bleSelfPkt.ttl(),
                          actions.bleSelfPkt.isMaster() ? 1 : 0,
                          actions.bleSelfPkt.isGpsValid() ? 1 : 0,
                          actions.bleSelfPkt.battery);
        }
    }
    if (actions.sendBleNodeInfo) {
        gBleMesh.enqueueMeshTx(actions.bleNodeInfoPkt, 200);
        if (gVerboseDebug) {
            Serial.printf("[BLE-TX] node_info seq=%u fw=%s\n",
                          actions.bleNodeInfoPkt.seq,
                          KOMPI_FW_VERSION);
        }
    }

    if (gEngine.config().role == kompi::DeviceRole::SLAVE) {
        gLora.setRxEnabled(false);
        if (actions.slaveLoraFallbackActive != gPrevSlaveLora) {
            gPrevSlaveLora = actions.slaveLoraFallbackActive;
            Serial.printf("[STATE] Slave LoRa fallback %s\n",
                          actions.slaveLoraFallbackActive ? "ACTIVATED" : "CLEARED");
        }
        if (actions.sendLoraSelf) {
            bool queued = gLora.transmitPacket(actions.loraSelfPkt);
            if (gVerboseDebug) {
                Serial.printf("[LORA-TX] seq=%u gps=%d bat=%u%% queued=%d\n",
                              actions.loraSelfPkt.seq,
                              actions.loraSelfPkt.isGpsValid() ? 1 : 0,
                              actions.loraSelfPkt.battery,
                              queued ? 1 : 0);
            }
        } else if (actions.sendLoraNodeInfo) {
            bool queued = gLora.transmitPacket(actions.loraNodeInfoPkt);
            if (gVerboseDebug) {
                Serial.printf("[LORA-TX] node_info seq=%u fw=%s queued=%d\n",
                              actions.loraNodeInfoPkt.seq,
                              KOMPI_FW_VERSION,
                              queued ? 1 : 0);
            }
        }
    } else {
        if (actions.masterWantLoraRx != gPrevMasterLora) {
            gPrevMasterLora = actions.masterWantLoraRx;
            Serial.printf("[STATE] Master LoRa RX %s\n",
                          actions.masterWantLoraRx ? "ENABLED" : "DISABLED (FEM sleep)");
        }
        gLora.setRxEnabled(actions.masterWantLoraRx);

        if (actions.sendPhoneSnapshot) {
            std::string fleetJson;
            gEngine.serializeFleetJson(fleetJson);
            gPhoneGatt.notifyTelemetryJson(fleetJson);
            if (gVerboseDebug && phoneConn) {
                Serial.printf("[PHONE-TX] Notified snapshot (%u B)\n",
                              static_cast<unsigned>(fleetJson.size()));
            }
        }
    }

    kompi::LedLinkState ledLink = kompi::LedLinkState::NO_SIGNAL;
    if (gEngine.config().role == kompi::DeviceRole::SLAVE) {
        if (actions.slaveLoraFallbackActive) {
            ledLink = kompi::LedLinkState::LORA_ACTIVE;
        } else if (gEngine.isSlaveBleLinked(nowMs) || phoneConn) {
            ledLink = kompi::LedLinkState::BLE_ACTIVE;
        }
    } else {
        if (actions.masterWantLoraRx) {
            ledLink = kompi::LedLinkState::LORA_ACTIVE;
        } else if (gEngine.peerCounts().bleActive > 0 || phoneConn) {
            ledLink = kompi::LedLinkState::BLE_ACTIVE;
        }
    }
    digitalWrite(PIN_STATUS_LED, gStatusLed.evaluate(nowMs, ledLink, false) ? HIGH : LOW);

    gBleMesh.poll(nowMs);

    if ((nowMs - gLastOledMs) >= KOMPI_OLED_UPDATE_MS) {
        gLastOledMs = nowMs;
        kompi::PeerCounts counts = gEngine.peerCounts();
        gBleMesh.updateAdvertisementMeta(
            gEngine.config().role,
            bat.percent,
            counts.totalActive,
            selfFix.valid,
            gLora.state() != kompi::LoraRadioState::IDLE);

        if (!gDisplay.isPowerOffHoldActive() && !gPowerOffScheduled) {
            gDisplay.render(
                gBleMesh.deviceName(),
                gEngine.config().role,
                gEngine.config().netId,
                selfFix,
                bat.percent,
                bat.vbatMv,
                counts,
                gLora.stateString(),
                phoneConn);
        }

        pushInfoAndDiag(nowMs, false, false);
    }

    if (phoneConn && (nowMs - gLastDiagPushMs) >= KOMPI_DIAG_NOTIFY_MS) {
        gLastDiagPushMs = nowMs;
        pushInfoAndDiag(nowMs, true);
    }

    if (gVerboseDebug && (nowMs - gLastHeartbeatMs) >= 5000) {
        gLastHeartbeatMs = nowMs;
        kompi::DiagnosticsCounters c = collectDiagCounters(nowMs);
        kompi::PeerCounts counts = gEngine.peerCounts();
        char hbAlt[16];
        if (c.gps.altValid) {
            snprintf(hbAlt, sizeof(hbAlt), "%.1fm", c.gps.altM);
        } else {
            snprintf(hbAlt, sizeof(hbAlt), "N/A");
        }
        Serial.printf("[HEARTBEAT] up=%lus role=%s mode=%s heap=%luKB bat=%u%%(%umV) gpsBytes=%lu sats=%u fix=%d alt=%s bleAdv=%lu meshTx=%lu meshRx=%lu peers(B:%u L:%u M:%u) lora=%s(tx:%lu/%lu rx:%lu/crc:%lu)\n",
                      static_cast<unsigned long>(c.uptimeS),
                      (gEngine.config().role == kompi::DeviceRole::MASTER) ? "MASTER" : "SLAVE",
                      kompi::TrackerEngine::loraModeString(gEngine.config().loraMode),
                      static_cast<unsigned long>(c.freeHeapKb),
                      c.batteryPct,
                      c.vbatMv,
                      static_cast<unsigned long>(c.gpsBytes),
                      static_cast<unsigned>(c.gps.sats),
                      c.gps.valid ? 1 : 0,
                      hbAlt,
                      static_cast<unsigned long>(c.bleAdv),
                      static_cast<unsigned long>(c.bleTx),
                      static_cast<unsigned long>(c.bleRx),
                      static_cast<unsigned>(counts.bleActive),
                      static_cast<unsigned>(counts.loraActive),
                      static_cast<unsigned>(counts.missingBle),
                      c.loraStateStr,
                      static_cast<unsigned long>(c.loraTxOk),
                      static_cast<unsigned long>(c.loraTxFail),
                      static_cast<unsigned long>(c.loraRxOk),
                      static_cast<unsigned long>(c.loraRxCrc));
    }

    delay(2);
}
