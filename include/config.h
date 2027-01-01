#pragma once

#include <stdint.h>

#define KOMPI_FW_MAJOR               0U
#define KOMPI_FW_MINOR               2U
#define KOMPI_FW_PATCH               3U
#define KOMPI_FW_VERSION             "0.2.3"
#define KOMPI_NODE_INFO_INTERVAL_MS  15000UL

#if defined(KOMPI_BOARD_TRACKER_V2)
#define KOMPI_BOARD_ID               "heltec_wireless_tracker_v2"
#define KOMPI_BOARD_NAME             "Heltec Wireless Tracker V2"
#define KOMPI_HW_REV                 20U
#define KOMPI_GPS_BAUD               115200
#else
#define KOMPI_BOARD_ID               "heltec_wifi_lora_32_v4.3"
#define KOMPI_BOARD_NAME             "Heltec WiFi LoRa 32 V4"
#define KOMPI_HW_REV                 43U
#define KOMPI_GPS_BAUD               9600
#endif

// --- BLE GATT UUIDs (Kompi Custom Service) ---
#define KOMPI_SERVICE_UUID           "7a1f0001-4b4f-4d50-4900-000000000001"
#define KOMPI_CHAR_TELEMETRY_UUID    "7a1f0002-4b4f-4d50-4900-000000000001"
#define KOMPI_CHAR_CONFIG_UUID       "7a1f0003-4b4f-4d50-4900-000000000001"
#define KOMPI_CHAR_DEVINFO_UUID      "7a1f0004-4b4f-4d50-4900-000000000001"
#define KOMPI_CHAR_DIAG_UUID         "7a1f0005-4b4f-4d50-4900-000000000001"
#define KOMPI_CHAR_OTA_CTRL_UUID     "7a1f0006-4b4f-4d50-4900-000000000001"
#define KOMPI_CHAR_OTA_DATA_UUID     "7a1f0007-4b4f-4d50-4900-000000000001"

// --- BLE OTA Parameters ---
#define KOMPI_OTA_WINDOW_CHUNKS      4U
#define KOMPI_OTA_INACTIVITY_MS      30000UL
#define KOMPI_OTA_MAX_CHUNK_BYTES    480U

// --- BLE Mesh Manufacturer ID & Network Defaults ---
#define KOMPI_COMPANY_ID             0x4B50  // 'K','P'
#define KOMPI_DEFAULT_NET_ID         0x4B50
#define KOMPI_BLE_AD_INFO_TYPE       0x01

// --- LoRa Regional Defaults (AU915 default; EU868 & US915 runtime-configurable) ---
#define KOMPI_LORA_AU915_DEFAULT_HZ     916800000UL
#define KOMPI_LORA_AU915_MIN_HZ         915000000UL
#define KOMPI_LORA_AU915_MAX_HZ         928000000UL
#define KOMPI_LORA_EU868_DEFAULT_HZ     869525000UL
#define KOMPI_LORA_EU868_MIN_HZ         863000000UL
#define KOMPI_LORA_EU868_MAX_HZ         870000000UL
#define KOMPI_LORA_EU868_HP_MIN_HZ      869400000UL
#define KOMPI_LORA_EU868_HP_MAX_HZ      869650000UL
#define KOMPI_LORA_EU868_STD_MAX_TX_DBM 14
#define KOMPI_LORA_US915_DEFAULT_HZ     906875000UL
#define KOMPI_LORA_US915_MIN_HZ         902000000UL
#define KOMPI_LORA_US915_MAX_HZ         928000000UL

#define KOMPI_LORA_FREQ_HZ              KOMPI_LORA_AU915_DEFAULT_HZ
#define KOMPI_LORA_BW_KHZ            125.0f
#define KOMPI_LORA_SF                9
#define KOMPI_LORA_CR                5           // 4/5
#define KOMPI_LORA_SYNC_WORD         0x34
#define KOMPI_LORA_PREAMBLE_LEN      8
#define KOMPI_LORA_DEFAULT_TX_DBM    22
#define KOMPI_LORA_MIN_TX_DBM        2
#define KOMPI_LORA_MAX_TX_DBM        27

// --- Mesh & Failover Timing Defaults ---
#define KOMPI_DEFAULT_REPORT_MS          5000UL
#define KOMPI_MIN_REPORT_MS              2000UL
#define KOMPI_MAX_REPORT_MS              60000UL
#define KOMPI_SLAVE_BLE_LOST_MS          20000UL
#define KOMPI_MASTER_SLAVE_MISSING_MS    20000UL
#define KOMPI_MASTER_PEER_OFFLINE_MS     600000UL  // 10 minutes
#define KOMPI_LORA_TX_INTERVAL_MS        8000UL
#define KOMPI_LORA_ONLY_TX_INTERVAL_MS   5000UL
#define KOMPI_LORA_TX_JITTER_MS          1500UL
#define KOMPI_DIAG_NOTIFY_MS             2000UL

// --- Mesh Limits ---
#define KOMPI_MESH_MAX_TTL               4
#define KOMPI_MESH_RELAY_TTL_LORA        3
#define KOMPI_MAX_FLEET_NODES            32
#define KOMPI_SEEN_CACHE_SIZE            64
#define KOMPI_SEEN_CACHE_EXPIRY_MS       30000UL

// --- BLE Timing ---
#define KOMPI_BLE_MESH_TX_BURST_MS       110UL
#define KOMPI_BLE_RELAY_JITTER_MIN_MS    15UL
#define KOMPI_BLE_RELAY_JITTER_MAX_MS    60UL
#define KOMPI_BLE_DEFAULT_MTU            23
#define KOMPI_BLE_PREFERRED_MTU          517

// --- UI / Button / Status LED ---
#define KOMPI_BTN_LONG_PRESS_MS          3000UL
#define KOMPI_BTN_HOLD_ANIM_START_MS     350UL
#define KOMPI_BTN_POWER_OFF_MS           3000UL
#define KOMPI_WAKE_HOLD_MS               1500UL
#define KOMPI_OLED_UPDATE_MS             500UL
#define KOMPI_TFT_AUTO_OFF_MS            60000UL
#define KOMPI_BATTERY_SAMPLE_MS          5000UL
#define KOMPI_LOW_BAT_ON_PCT             20U
#define KOMPI_LOW_BAT_OFF_PCT            25U
#define KOMPI_LED_CYCLE_MS               3000UL
#define KOMPI_LED_OTA_HALF_PERIOD_MS     150UL
