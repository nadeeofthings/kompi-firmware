#include "display_ui.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <SSD1306Wire.h>
#include <Wire.h>
#include "board_pins.h"
#include "config.h"

namespace kompi {

namespace {
SSD1306Wire gOled(0x3C, PIN_OLED_SDA, PIN_OLED_SCL, GEOMETRY_128_64, I2C_ONE, 400000);
}

void DisplayUi::init() {
    pinMode(PIN_USER_BTN, INPUT_PULLUP);
    delay(50);  // Allow Vext 3.3V rail & OLED charge-pump caps to stabilize
    pinMode(PIN_OLED_RST, OUTPUT);
    digitalWrite(PIN_OLED_RST, LOW);
    delay(15);
    digitalWrite(PIN_OLED_RST, HIGH);
    delay(20);

    gOled.init();
    gOled.flipScreenVertically();
    gOled.setFont(ArialMT_Plain_10);
    gOled.clear();
    gOled.drawString(0, 0, "Kompi Tracker");
    gOled.drawString(0, 14, "Initializing...");
    gOled.display();

    // Probe SSD1315 I2C ACK at 0x3C after OLED init
    Wire.beginTransmission(0x3C);
    probeErr_ = Wire.endTransmission();
    detected_ = (probeErr_ == 0);
}

void DisplayUi::scanI2c(uint8_t& outFoundAddr) {
    outFoundAddr = 0;
    for (uint8_t addr = 1; addr < 127; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            outFoundAddr = addr;
            return;
        }
    }
}

void DisplayUi::toggleScreen() {
    screenOn_ = !screenOn_;
    if (screenOn_) {
        gOled.displayOn();
    } else {
        gOled.displayOff();
    }
}

void DisplayUi::render(
    const char* deviceName,
    DeviceRole role,
    uint16_t netId,
    const GpsFix& gps,
    uint8_t batteryPct,
    uint16_t vbatMv,
    const PeerCounts& counts,
    const char* loraState,
    bool phoneConnected) {
    if (!screenOn_) return;

    char line[40];
    gOled.clear();

    snprintf(line, sizeof(line), "%s  %u%%",
             deviceName ? deviceName : "KOMPI",
             static_cast<unsigned>(batteryPct));
    gOled.drawString(0, 0, line);

    snprintf(line, sizeof(line), "Role:%s Net:%04X",
             (role == DeviceRole::MASTER) ? "MSTR" : "SLAV",
             netId);
    gOled.drawString(0, 13, line);

    if (gps.valid) {
        snprintf(line, sizeof(line), "GPS:%us %.3f,%.3f",
                 static_cast<unsigned>(gps.sats), gps.lat, gps.lon);
    } else {
        snprintf(line, sizeof(line), "GPS:NO FIX (S:%u)",
                 static_cast<unsigned>(gps.sats));
    }
    gOled.drawString(0, 26, line);

    snprintf(line, sizeof(line), "BLE:%u LoRa:%u Miss:%u",
             static_cast<unsigned>(counts.bleActive),
             static_cast<unsigned>(counts.loraActive),
             static_cast<unsigned>(counts.missingBle));
    gOled.drawString(0, 39, line);

    snprintf(line, sizeof(line), "RF:%s Ph:%s %umV",
             loraState ? loraState : "IDLE",
             phoneConnected ? "ON" : "--",
             static_cast<unsigned>(vbatMv));
    gOled.drawString(0, 52, line);

    gOled.display();
}

ButtonEvent DisplayUi::pollButton(uint32_t nowMs) {
    bool down = (digitalRead(PIN_USER_BTN) == LOW);
    if (down && !btnLastDown_) {
        btnLastDown_ = true;
        longFired_ = false;
        btnDownMs_ = nowMs;
        return ButtonEvent::NONE;
    }

    if (down && btnLastDown_) {
        if (!longFired_ && (nowMs - btnDownMs_) >= KOMPI_BTN_LONG_PRESS_MS) {
            longFired_ = true;
            return ButtonEvent::LONG_PRESS_3S;
        }
        return ButtonEvent::NONE;
    }

    if (!down && btnLastDown_) {
        btnLastDown_ = false;
        if (!longFired_ && (nowMs - btnDownMs_) >= 40) {
            return ButtonEvent::SHORT_PRESS;
        }
    }
    return ButtonEvent::NONE;
}

}  // namespace kompi
#endif
