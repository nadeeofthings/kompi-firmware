#pragma once

#if defined(KOMPI_BOARD_TRACKER_V2)

// Verified against Heltec Wireless Tracker V2 (Heltec_ESP32 / Meshtastic variant)
// MCU: ESP32-S3FN8 (8MB Flash, no PSRAM)

// --- SX1262 LoRa Transceiver (SPI) ---
#define PIN_LORA_NSS      8
#define PIN_LORA_SCK      9
#define PIN_LORA_MOSI     10
#define PIN_LORA_MISO     11
#define PIN_LORA_RST      12
#define PIN_LORA_BUSY     13
#define PIN_LORA_DIO1     14

// --- External FEM / PA (KCT8103L) ---
// PWR=7 (VFEM_Ctrl), CSD=4 (chip enable), CTX=5 (HIGH=TX/bypass, LOW=RX LNA)
// DIO2 -> CPS automatically switches TX/RX RF path
#define PIN_LORA_FEM_PWR       7
#define PIN_LORA_FEM_EN        4
#define PIN_LORA_FEM_CTX       5

// --- UC6580 Dual-Band GNSS (UART1 @ 115200 baud) ---
#define PIN_GPS_RX        33  // ESP32 RX <- UC6580 TX
#define PIN_GPS_TX        34  // ESP32 TX -> UC6580 RX
#define PIN_GPS_RST       35  // Active LOW GNSS reset
#define PIN_GPS_PPS       36

// --- Switched Vext Rail (Shared GNSS + TFT) ---
#define PIN_VEXT_CTRL          3     // HIGH = ON, LOW = OFF
#define KOMPI_VEXT_ON_LEVEL    HIGH
#define KOMPI_VEXT_OFF_LEVEL   LOW
#define KOMPI_VGNSS_SHARED_VEXT 1

// --- Battery ADC ---
#define PIN_ADC_CTRL           2     // INPUT_PULLUP / active-HIGH enables VBAT divider
#define KOMPI_ADC_USE_PULLUP   1
#define PIN_VBAT_READ          1     // ADC1_CH0; R=390k / 100k -> VBAT = VADC * 4.9

// --- Onboard 0.96" 160x80 ST7735S Color TFT (SPI3 / FSPI) ---
#define PIN_TFT_CS        38
#define PIN_TFT_RST       39
#define PIN_TFT_DC        40
#define PIN_TFT_SCLK      41
#define PIN_TFT_MOSI      42
#define PIN_TFT_BL        21  // Backlight enable (HIGH = ON)

// --- User Button & Status LED ---
#define PIN_USER_BTN      0   // USER / BOOT (active LOW)
#define PIN_STATUS_LED    18  // Status LED (active HIGH)

#else

// Legacy: Heltec WiFi LoRa 32 V4.2 / V4.3

// --- SX1262 LoRa Transceiver (SPI) ---
#define PIN_LORA_NSS      8
#define PIN_LORA_SCK      9
#define PIN_LORA_MOSI     10
#define PIN_LORA_MISO     11
#define PIN_LORA_RST      12
#define PIN_LORA_BUSY     13
#define PIN_LORA_DIO1     14

// --- External FEM / PA ---
// V4.2 (GC1109):   PWR=7, CSD=2, CPS=46 (DIO2 drives CTX)
// V4.3 (KCT8103L): PWR=7, CSD=2, CTX=5  (DIO2 drives CPS; GPIO5 HIGH=TX, LOW=RX LNA)
#define PIN_LORA_FEM_PWR       7   // VFEM_Ctrl -> TLV75733 EN (HIGH = 3.3V ON)
#define PIN_LORA_FEM_EN        2   // PA_CSD (HIGH = chip enabled, LOW = shutdown)
#define PIN_LORA_FEM_CTX       5   // KCT8103L (V4.3) PA_CTX (HIGH = TX PA, LOW = RX LNA)
#define PIN_LORA_FEM_PA        46  // GC1109 (V4.2) PA_CPS (HIGH = TX PA, LOW = RX/bypass)

// --- NEO-6M GPS (UART1) ---
#define PIN_GPS_RX        39  // ESP32 RX <- GPS TX
#define PIN_GPS_TX        38  // ESP32 TX -> GPS RX
#define PIN_VGNSS_CTRL    34  // Active LOW P-MOSFET powering onboard GNSS 3.3V rail
#define PIN_GPS_WAKEUP    40
#define PIN_GPS_PPS       41
#define PIN_GPS_RST       42

// --- Battery ADC ---
#define PIN_ADC_CTRL      37  // HIGH = enable VBAT divider measurement
#define PIN_VBAT_READ     1   // ADC1_CH0; divider is R27=390k / R28=100k -> VBAT = VADC * 4.9

// --- OLED SSD1315 (I2C) & External Power ---
#define PIN_OLED_SDA      17
#define PIN_OLED_SCL      18
#define PIN_OLED_RST      21
#define PIN_VEXT_CTRL          36    // Active LOW P-MOSFET powering Ve / OLED
#define KOMPI_VEXT_ON_LEVEL    LOW
#define KOMPI_VEXT_OFF_LEVEL   HIGH

// --- User Button & Status LED ---
#define PIN_USER_BTN      0   // PRG / USER_SW (active LOW, 10k pull-up)
#define PIN_STATUS_LED    35  // White LED (active HIGH)

#endif
