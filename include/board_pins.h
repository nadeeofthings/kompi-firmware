#pragma once

// Verified against Heltec WiFi LoRa 32 V4.2 schematic (WiFi_LoRa_32_V4.2.pdf)
// and V4_pinmap.png.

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
#define PIN_VEXT_CTRL     36  // Active LOW P-MOSFET powering Ve / OLED

// --- User Button & Status LED ---
#define PIN_USER_BTN      0   // PRG / USER_SW (active LOW, 10k pull-up)
#define PIN_STATUS_LED    35  // White LED (active HIGH)
