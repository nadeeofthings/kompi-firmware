#include "storage.h"

#ifdef ARDUINO
#include <Preferences.h>

namespace kompi {

namespace {
constexpr const char* NVS_NS = "kompi";
}

TrackerConfig StorageManager::loadConfig() {
    TrackerConfig cfg{};
    Preferences prefs;
    if (!prefs.begin(NVS_NS, true)) {
        // First boot: namespace not yet created; persist defaults so NVS is initialized.
        saveConfig(cfg);
        return cfg;
    }

    uint8_t roleVal = prefs.getUChar("role", static_cast<uint8_t>(DeviceRole::SLAVE));
    cfg.role = (roleVal == static_cast<uint8_t>(DeviceRole::MASTER))
                   ? DeviceRole::MASTER
                   : DeviceRole::SLAVE;

    cfg.netId = prefs.getUShort("net_id", KOMPI_DEFAULT_NET_ID);
    if (cfg.netId == 0) cfg.netId = KOMPI_DEFAULT_NET_ID;

    cfg.reportIntervalMs = prefs.getULong("report_ms", KOMPI_DEFAULT_REPORT_MS);
    if (cfg.reportIntervalMs < KOMPI_MIN_REPORT_MS) cfg.reportIntervalMs = KOMPI_MIN_REPORT_MS;
    if (cfg.reportIntervalMs > KOMPI_MAX_REPORT_MS) cfg.reportIntervalMs = KOMPI_MAX_REPORT_MS;

    uint8_t loraModeVal = prefs.getUChar("lora_mode", static_cast<uint8_t>(LoraModeConfig::AUTO));
    cfg.loraMode = (loraModeVal == static_cast<uint8_t>(LoraModeConfig::FORCE_ON))
                       ? LoraModeConfig::FORCE_ON
                       : LoraModeConfig::AUTO;

    int8_t txDbm = prefs.getChar("tx_dbm", KOMPI_LORA_DEFAULT_TX_DBM);
    if (txDbm < KOMPI_LORA_MIN_TX_DBM) txDbm = KOMPI_LORA_MIN_TX_DBM;
    if (txDbm > KOMPI_LORA_MAX_TX_DBM) txDbm = KOMPI_LORA_MAX_TX_DBM;
    cfg.loraTxPowerDbm = txDbm;

    uint32_t freqHz = prefs.getULong("lora_hz", KOMPI_LORA_FREQ_HZ);
    if (freqHz < 915000000UL || freqHz > 928000000UL) {
        freqHz = KOMPI_LORA_FREQ_HZ;
    }
    cfg.loraFreqHz = freqHz;

    prefs.end();
    return cfg;
}

void StorageManager::saveConfig(const TrackerConfig& cfg) {
    Preferences prefs;
    if (!prefs.begin(NVS_NS, false)) {
        return;
    }
    prefs.putUChar("role", static_cast<uint8_t>(cfg.role));
    prefs.putUShort("net_id", cfg.netId);
    prefs.putULong("report_ms", cfg.reportIntervalMs);
    // Never persist transient LORA_ONLY test mode across reboots
    uint8_t savedLoraMode = (cfg.loraMode == LoraModeConfig::FORCE_ON)
                                ? static_cast<uint8_t>(LoraModeConfig::FORCE_ON)
                                : static_cast<uint8_t>(LoraModeConfig::AUTO);
    prefs.putUChar("lora_mode", savedLoraMode);
    prefs.putChar("tx_dbm", cfg.loraTxPowerDbm);
    prefs.putULong("lora_hz", cfg.loraFreqHz);
    prefs.end();
}

}  // namespace kompi
#endif
