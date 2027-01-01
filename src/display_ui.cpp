#include "display_ui.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <SPI.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "board_pins.h"
#include "config.h"

#if defined(KOMPI_BOARD_TRACKER_V2)

namespace kompi {

namespace {

constexpr uint16_t TFT_W      = 160;
constexpr uint16_t TFT_H      = 80;
constexpr uint8_t  TFT_XSTART = 0;
constexpr uint8_t  TFT_YSTART = 24;

// ST7735S color palette (RGB565)
constexpr uint16_t COL_BG       = 0x0841;  // Dark slate
constexpr uint16_t COL_HDR_MSTR    = 0x1A7B;  // Deep sky blue
constexpr uint16_t COL_HDR_SLAV    = 0x03B3;  // Teal
constexpr uint16_t COL_HDR_OTA     = 0xCA80;  // Amber
constexpr uint16_t COL_HDR_PWR_OFF = 0x9000;  // Deep red
constexpr uint16_t COL_HDR_PWR_ON  = 0x04A3;  // Deep green
constexpr uint16_t COL_WHITE       = 0xFFFF;
constexpr uint16_t COL_MUTED       = 0x8430;  // Muted gray
constexpr uint16_t COL_GREEN       = 0x2EE9;
constexpr uint16_t COL_YELLOW      = 0xFE60;
constexpr uint16_t COL_ORANGE      = 0xFD20;
constexpr uint16_t COL_RED         = 0xF9A6;
constexpr uint16_t COL_CYAN     = 0x3E5F;
constexpr uint16_t COL_BAR_BG   = 0x2124;

SPIClass    gTftSpi(FSPI);  // Separate SPI controller from LoRa (HSPI)
SPISettings gTftSpiCfg(20000000, MSBFIRST, SPI_MODE0);
uint8_t     gFrameBuf[TFT_W * TFT_H * 2];  // 25.6 KB off-screen RGB565 (big-endian bytes) framebuffer

// Classic 5x7 ASCII bitmap font (0x20..0x7E), 5 columns per glyph, LSB = top pixel.
static const uint8_t FONT_5X7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' '
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x14,0x08,0x3E,0x08,0x14}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x08,0x14,0x22,0x41,0x00}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x00,0x41,0x22,0x14,0x08}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x7F,0x41,0x41,0x00}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\'
    {0x00,0x41,0x41,0x7F,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
    {0x00,0x01,0x02,0x04,0x00}, // '`'
    {0x20,0x54,0x54,0x54,0x78}, // 'a'
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'
    {0x38,0x44,0x44,0x44,0x20}, // 'c'
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'
    {0x38,0x54,0x54,0x54,0x18}, // 'e'
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'
    {0x0C,0x52,0x52,0x52,0x3E}, // 'g'
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'
    {0x7F,0x10,0x28,0x44,0x00}, // 'k'
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'
    {0x7C,0x04,0x18,0x04,0x78}, // 'm'
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'
    {0x38,0x44,0x44,0x44,0x38}, // 'o'
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'
    {0x48,0x54,0x54,0x54,0x20}, // 's'
    {0x04,0x3F,0x44,0x40,0x20}, // 't'
    {0x3C,0x40,0x40,0x20,0x7C}, // 'u'
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'
    {0x44,0x28,0x10,0x28,0x44}, // 'x'
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'
    {0x00,0x08,0x36,0x41,0x00}, // '{'
    {0x00,0x00,0x7F,0x00,0x00}, // '|'
    {0x00,0x41,0x36,0x08,0x00}, // '}'
    {0x10,0x08,0x08,0x10,0x08}, // '~'
};

void tftCmd(uint8_t cmd) {
    gTftSpi.beginTransaction(gTftSpiCfg);
    digitalWrite(PIN_TFT_CS, LOW);
    digitalWrite(PIN_TFT_DC, LOW);
    gTftSpi.transfer(cmd);
    digitalWrite(PIN_TFT_CS, HIGH);
    gTftSpi.endTransaction();
}

void tftData(const uint8_t* data, size_t len) {
    if (!data || len == 0) return;
    gTftSpi.beginTransaction(gTftSpiCfg);
    digitalWrite(PIN_TFT_CS, LOW);
    digitalWrite(PIN_TFT_DC, HIGH);
    gTftSpi.writeBytes(data, static_cast<uint32_t>(len));
    digitalWrite(PIN_TFT_CS, HIGH);
    gTftSpi.endTransaction();
}

void tftCmdArgs(uint8_t cmd, const uint8_t* args, size_t len) {
    tftCmd(cmd);
    if (args && len > 0) {
        tftData(args, len);
    }
}

void tftSetWindow(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
    const uint8_t col[] = {0x00, static_cast<uint8_t>(x0 + TFT_XSTART),
                           0x00, static_cast<uint8_t>(x1 + TFT_XSTART)};
    const uint8_t row[] = {0x00, static_cast<uint8_t>(y0 + TFT_YSTART),
                           0x00, static_cast<uint8_t>(y1 + TFT_YSTART)};
    tftCmdArgs(0x2A, col, sizeof(col));  // CASET
    tftCmdArgs(0x2B, row, sizeof(row));  // RASET
    tftCmd(0x2C);                        // RAMWR
}

void tftFlush() {
    tftSetWindow(0, 0, TFT_W - 1, TFT_H - 1);
    tftData(gFrameBuf, sizeof(gFrameBuf));
}

inline void fbSetPixel(int x, int y, uint16_t col) {
    if (x < 0 || x >= TFT_W || y < 0 || y >= TFT_H) return;
    const size_t idx = (static_cast<size_t>(y) * TFT_W + static_cast<size_t>(x)) * 2;
    gFrameBuf[idx] = static_cast<uint8_t>(col >> 8);
    gFrameBuf[idx + 1] = static_cast<uint8_t>(col & 0xFF);
}

void fbFillRect(int x, int y, int w, int h, uint16_t col) {
    if (w <= 0 || h <= 0) return;
    int x0 = (x < 0) ? 0 : x;
    int y0 = (y < 0) ? 0 : y;
    int x1 = (x + w > TFT_W) ? TFT_W : (x + w);
    int y1 = (y + h > TFT_H) ? TFT_H : (y + h);
    const uint8_t hi = static_cast<uint8_t>(col >> 8);
    const uint8_t lo = static_cast<uint8_t>(col & 0xFF);
    for (int py = y0; py < y1; ++py) {
        size_t base = (static_cast<size_t>(py) * TFT_W + static_cast<size_t>(x0)) * 2;
        for (int px = x0; px < x1; ++px) {
            gFrameBuf[base++] = hi;
            gFrameBuf[base++] = lo;
        }
    }
}

void fbDrawChar(int x, int y, char c, uint16_t fg, uint8_t scale = 1) {
    uint8_t idx = (c >= 0x20 && c <= 0x7E) ? static_cast<uint8_t>(c - 0x20) : 0;
    const uint8_t* cols = FONT_5X7[idx];
    for (int col = 0; col < 5; ++col) {
        uint8_t bits = cols[col];
        for (int row = 0; row < 7; ++row) {
            if (bits & (1U << row)) {
                if (scale == 1) {
                    fbSetPixel(x + col, y + row, fg);
                } else {
                    fbFillRect(x + col * scale, y + row * scale, scale, scale, fg);
                }
            }
        }
    }
}

void fbDrawText(int x, int y, const char* s, uint16_t fg, uint8_t scale = 1) {
    if (!s) return;
    int cx = x;
    while (*s) {
        if (cx + 6 * scale > TFT_W) break;
        fbDrawChar(cx, y, *s++, fg, scale);
        cx += 6 * scale;
    }
}

void fbDrawRightText(int rightX, int y, const char* s, uint16_t fg, uint8_t scale = 1) {
    if (!s) return;
    int w = static_cast<int>(std::strlen(s)) * 6 * scale;
    fbDrawText(rightX - w, y, s, fg, scale);
}

void initSt7735Panel() {
    pinMode(PIN_TFT_CS, OUTPUT);
    pinMode(PIN_TFT_DC, OUTPUT);
    pinMode(PIN_TFT_RST, OUTPUT);
    pinMode(PIN_TFT_BL, OUTPUT);
    digitalWrite(PIN_TFT_CS, HIGH);
    digitalWrite(PIN_TFT_DC, HIGH);
    digitalWrite(PIN_TFT_BL, LOW);

    gTftSpi.begin(PIN_TFT_SCLK, -1, PIN_TFT_MOSI, -1);

    digitalWrite(PIN_TFT_RST, HIGH);
    delay(5);
    digitalWrite(PIN_TFT_RST, LOW);
    delay(20);
    digitalWrite(PIN_TFT_RST, HIGH);
    delay(120);

    tftCmd(0x01);  // SWRESET
    delay(150);
    tftCmd(0x11);  // SLPOUT
    delay(150);

    static const uint8_t frm1[] = {0x01, 0x2C, 0x2D};
    static const uint8_t frm3[] = {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D};
    static const uint8_t invc[] = {0x07};
    static const uint8_t pwr1[] = {0xA2, 0x02, 0x84};
    static const uint8_t pwr2[] = {0xC5};
    static const uint8_t pwr3[] = {0x0A, 0x00};
    static const uint8_t pwr4[] = {0x8A, 0x2A};
    static const uint8_t pwr5[] = {0x8A, 0xEE};
    static const uint8_t vmc1[] = {0x0E};
    // MY (0x80) | MV (0x20) | BGR (0x08) = 0xA8 (landscape 160x80 on Tracker V2)
    static const uint8_t mad[]  = {0xA8};
    static const uint8_t colm[] = {0x05};  // 16-bit RGB565
    static const uint8_t gmp[]  = {0x02,0x1C,0x07,0x12,0x37,0x32,0x29,0x2D,0x29,0x25,0x2B,0x39,0x00,0x01,0x03,0x10};
    static const uint8_t gmn[]  = {0x03,0x1D,0x07,0x06,0x2E,0x2C,0x29,0x2D,0x2E,0x2E,0x37,0x3F,0x00,0x00,0x02,0x10};

    tftCmdArgs(0xB1, frm1, sizeof(frm1));
    tftCmdArgs(0xB2, frm1, sizeof(frm1));
    tftCmdArgs(0xB3, frm3, sizeof(frm3));
    tftCmdArgs(0xB4, invc, sizeof(invc));
    tftCmdArgs(0xC0, pwr1, sizeof(pwr1));
    tftCmdArgs(0xC1, pwr2, sizeof(pwr2));
    tftCmdArgs(0xC2, pwr3, sizeof(pwr3));
    tftCmdArgs(0xC3, pwr4, sizeof(pwr4));
    tftCmdArgs(0xC4, pwr5, sizeof(pwr5));
    tftCmdArgs(0xC5, vmc1, sizeof(vmc1));
    tftCmd(0x20);  // INVOFF (Wireless Tracker V2 panel is non-inverted)
    tftCmdArgs(0x36, mad, sizeof(mad));
    tftCmdArgs(0x3A, colm, sizeof(colm));
    tftCmdArgs(0xE0, gmp, sizeof(gmp));
    tftCmdArgs(0xE1, gmn, sizeof(gmn));
    tftCmd(0x13);  // NORON
    delay(10);
    tftCmd(0x29);  // DISPON
    delay(50);

    digitalWrite(PIN_TFT_BL, HIGH);
}

}  // namespace

void DisplayUi::initPanelOnly() {
    pinMode(PIN_USER_BTN, INPUT_PULLUP);
    if (!panelInitialized_) {
        initSt7735Panel();
        panelInitialized_ = true;
    }
    probeErr_ = 0;
    detected_ = true;
    screenOn_ = true;
    otaScreenActive_ = false;
    lastWakeMs_ = millis();
}

void DisplayUi::init() {
    initPanelOnly();

    fbFillRect(0, 0, TFT_W, TFT_H, COL_BG);
    fbFillRect(0, 0, TFT_W, 16, COL_HDR_SLAV);
    fbDrawText(4, 5, "KOMPI TRACKER V2", COL_WHITE);
    fbDrawText(4, 28, "Initializing...", COL_CYAN);
    fbDrawText(4, 44, "FW v" KOMPI_FW_VERSION, COL_MUTED);
    tftFlush();
}

void DisplayUi::ignoreUntilButtonRelease() {
    if (digitalRead(PIN_USER_BTN) == LOW) {
        waitForRelease_ = true;
        btnLastDown_ = false;
        longFired_ = false;
        powerHoldAnimActive_ = false;
    }
}

void DisplayUi::scanI2c(uint8_t& outFoundAddr) {
    outFoundAddr = 0;
}

void DisplayUi::wakeScreen(uint32_t nowMs) {
    lastWakeMs_ = nowMs;
    if (!screenOn_) {
        tftCmd(0x11);  // SLPOUT
        delay(10);
        tftCmd(0x29);  // DISPON
        digitalWrite(PIN_TFT_BL, HIGH);
        screenOn_ = true;
    }
}

void DisplayUi::sleepScreen() {
    if (screenOn_) {
        digitalWrite(PIN_TFT_BL, LOW);
        tftCmd(0x28);  // DISPOFF
        tftCmd(0x10);  // SLPIN
        screenOn_ = false;
    }
}

void DisplayUi::toggleScreen(uint32_t nowMs) {
    if (screenOn_) {
        sleepScreen();
    } else {
        wakeScreen(nowMs);
    }
}

void DisplayUi::tick(uint32_t nowMs) {
    if (screenOn_ && !otaScreenActive_ &&
        (nowMs - lastWakeMs_) >= KOMPI_TFT_AUTO_OFF_MS) {
        sleepScreen();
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
    otaScreenActive_ = false;
    if (!screenOn_) return;

    char line[36];
    fbFillRect(0, 0, TFT_W, TFT_H, COL_BG);

    // Header bar (role color + node name + battery)
    uint16_t hdrCol = (role == DeviceRole::MASTER) ? COL_HDR_MSTR : COL_HDR_SLAV;
    fbFillRect(0, 0, TFT_W, 15, hdrCol);
    fbDrawText(4, 4, deviceName ? deviceName : "KOMPI", COL_WHITE);

    uint16_t batCol = (batteryPct <= KOMPI_LOW_BAT_ON_PCT)
                          ? COL_RED
                          : ((batteryPct <= 45) ? COL_YELLOW : COL_GREEN);
    snprintf(line, sizeof(line), "%u%%", static_cast<unsigned>(batteryPct));
    fbDrawRightText(TFT_W - 3, 4, line, batCol);

    // Row 1: Role + Net ID + FW
    snprintf(line, sizeof(line), "%s  Net:%04X",
             (role == DeviceRole::MASTER) ? "MASTER" : "SLAVE", netId);
    fbDrawText(4, 19, line, COL_CYAN);
    fbDrawRightText(TFT_W - 3, 19, "v" KOMPI_FW_VERSION, COL_MUTED);

    // Row 2: GPS fix, coordinates & altitude
    if (gps.valid) {
        if (gps.altValid) {
            snprintf(line, sizeof(line), "G:%u %.2f,%.2f %ldm",
                     static_cast<unsigned>(gps.sats), gps.lat, gps.lon,
                     static_cast<long>(std::lround(gps.altM)));
        } else {
            snprintf(line, sizeof(line), "GPS:%us %.2f,%.2f",
                     static_cast<unsigned>(gps.sats), gps.lat, gps.lon);
        }
        fbDrawText(4, 32, line, COL_GREEN);
    } else {
        snprintf(line, sizeof(line), "GPS:WAIT (%u sats)",
                 static_cast<unsigned>(gps.sats));
        fbDrawText(4, 32, line, COL_YELLOW);
    }

    // Row 3: Mesh peer counters
    snprintf(line, sizeof(line), "BLE:%u LoRa:%u Miss:%u",
             static_cast<unsigned>(counts.bleActive),
             static_cast<unsigned>(counts.loraActive),
             static_cast<unsigned>(counts.missingBle));
    fbDrawText(4, 45, line, COL_WHITE);

    // Row 4: Radio state + Phone BLE + Battery mV
    snprintf(line, sizeof(line), "RF:%s PH:%s %umV",
             loraState ? loraState : "IDLE",
             phoneConnected ? "ON" : "--",
             static_cast<unsigned>(vbatMv));
    fbDrawText(4, 58, line, COL_MUTED);

    // Row 5: Button hint
    fbDrawText(4, 70, "BTN:Scr  Hold3s:Off", 0x52AA);

    tftFlush();
}

void DisplayUi::renderHoldProgress(
    const char* title,
    const char* hint,
    uint8_t pct,
    uint8_t countdownSec,
    bool isPowerOn) {
    otaScreenActive_ = false;
    wakeScreen(millis());
    if (pct > 100) pct = 100;

    fbFillRect(0, 0, TFT_W, TFT_H, COL_BG);
    fbFillRect(0, 0, TFT_W, 15, isPowerOn ? COL_HDR_PWR_ON : COL_HDR_PWR_OFF);
    fbDrawText(4, 4, title ? title : "", COL_WHITE);

    constexpr int bx = 8;
    constexpr int by = 22;
    constexpr int bw = TFT_W - 16;
    constexpr int bh = 13;
    fbFillRect(bx, by, bw, bh, COL_BAR_BG);
    int fillW = (bw * static_cast<int>(pct)) / 100;
    if (fillW > 0) {
        uint16_t barCol = isPowerOn ? COL_GREEN : ((pct < 60) ? COL_ORANGE : COL_RED);
        fbFillRect(bx, by, fillW, bh, barCol);
    }

    char centerStr[12];
    if (!isPowerOn && countdownSec > 0) {
        snprintf(centerStr, sizeof(centerStr), "%u", static_cast<unsigned>(countdownSec));
    } else if (!isPowerOn && pct >= 100) {
        snprintf(centerStr, sizeof(centerStr), "OFF");
    } else {
        snprintf(centerStr, sizeof(centerStr), "%u%%", static_cast<unsigned>(pct));
    }
    int cw = static_cast<int>(std::strlen(centerStr)) * 12;
    int cx = (TFT_W - cw) / 2;
    fbDrawText(cx < 4 ? 4 : cx, 42, centerStr, isPowerOn ? COL_GREEN : COL_WHITE, 2);

    if (hint && hint[0] != '\0') {
        fbDrawText(4, 66, hint, COL_MUTED);
    }
    tftFlush();
}

void DisplayUi::renderShutdownNotice(const char* title, const char* subtitle) {
    otaScreenActive_ = false;
    wakeScreen(millis());

    fbFillRect(0, 0, TFT_W, TFT_H, COL_BG);
    fbFillRect(0, 0, TFT_W, 15, COL_HDR_PWR_OFF);
    fbDrawText(4, 4, title ? title : "SHUTTING DOWN", COL_WHITE);
    fbFillRect(8, 25, TFT_W - 16, 12, COL_RED);
    if (subtitle && subtitle[0] != '\0') {
        fbDrawText(8, 48, subtitle, COL_WHITE);
    }
    tftFlush();
}

void DisplayUi::powerDownForSleep() {
    pinMode(PIN_TFT_BL, OUTPUT);
    digitalWrite(PIN_TFT_BL, LOW);
    if (panelInitialized_) {
        tftCmd(0x28);  // DISPOFF
        tftCmd(0x10);  // SLPIN
        gTftSpi.end();
        panelInitialized_ = false;
    }
    pinMode(PIN_TFT_CS, OUTPUT);
    pinMode(PIN_TFT_RST, OUTPUT);
    pinMode(PIN_TFT_DC, OUTPUT);
    pinMode(PIN_TFT_SCLK, OUTPUT);
    pinMode(PIN_TFT_MOSI, OUTPUT);
    digitalWrite(PIN_TFT_CS, LOW);
    digitalWrite(PIN_TFT_RST, LOW);
    digitalWrite(PIN_TFT_DC, LOW);
    digitalWrite(PIN_TFT_SCLK, LOW);
    digitalWrite(PIN_TFT_MOSI, LOW);
    screenOn_ = false;
}

void DisplayUi::renderOta(uint8_t pct, uint32_t received, uint32_t total) {
    otaScreenActive_ = true;
    wakeScreen(millis());
    if (pct > 100) pct = 100;

    char line[32];
    fbFillRect(0, 0, TFT_W, TFT_H, COL_BG);
    fbFillRect(0, 0, TFT_W, 15, COL_HDR_OTA);
    fbDrawText(4, 4, "BLE OTA UPDATE", COL_WHITE);

    snprintf(line, sizeof(line), "%u%%", static_cast<unsigned>(pct));
    fbDrawText(4, 22, line, COL_WHITE, 2);

    // Progress bar
    constexpr int bx = 4;
    constexpr int by = 43;
    constexpr int bw = TFT_W - 8;
    constexpr int bh = 12;
    fbFillRect(bx, by, bw, bh, COL_BAR_BG);
    int fillW = (bw * static_cast<int>(pct)) / 100;
    if (fillW > 0) {
        fbFillRect(bx, by, fillW, bh, (pct == 100) ? COL_GREEN : COL_CYAN);
    }

    snprintf(line, sizeof(line), "%lu / %lu KB",
             static_cast<unsigned long>(received / 1024UL),
             static_cast<unsigned long>(total / 1024UL));
    fbDrawText(4, 62, line, COL_MUTED);

    tftFlush();
}

ButtonEvent DisplayUi::pollButton(uint32_t nowMs) {
    bool down = (digitalRead(PIN_USER_BTN) == LOW);
    if (waitForRelease_) {
        if (!down) {
            waitForRelease_ = false;
            btnLastDown_ = false;
            longFired_ = false;
            powerHoldAnimActive_ = false;
        }
        return ButtonEvent::NONE;
    }

    if (down && !btnLastDown_) {
        btnLastDown_ = true;
        longFired_ = false;
        powerHoldAnimActive_ = false;
        btnDownMs_ = nowMs;
        return ButtonEvent::NONE;
    }

    if (down && btnLastDown_) {
        uint32_t held = nowMs - btnDownMs_;
        if (!longFired_ && held >= KOMPI_BTN_POWER_OFF_MS) {
            longFired_ = true;
            powerHoldAnimActive_ = false;
            return ButtonEvent::POWER_OFF_CONFIRMED;
        }
        if (!longFired_ && held >= KOMPI_BTN_HOLD_ANIM_START_MS) {
            powerHoldAnimActive_ = true;
        }
        return ButtonEvent::NONE;
    }

    if (!down && btnLastDown_) {
        bool wasAnim = powerHoldAnimActive_;
        uint32_t held = nowMs - btnDownMs_;
        btnLastDown_ = false;
        powerHoldAnimActive_ = false;
        if (longFired_) {
            return ButtonEvent::NONE;
        }
        if (wasAnim) {
            return ButtonEvent::POWER_OFF_CANCELLED;
        }
        if (held >= 40) {
            return ButtonEvent::SHORT_PRESS;
        }
    }
    return ButtonEvent::NONE;
}

}  // namespace kompi

#else  // Legacy SSD1315 I2C OLED (Heltec WiFi LoRa 32 V4)

#include <SSD1306Wire.h>
#include <Wire.h>

namespace kompi {

namespace {
SSD1306Wire gOled(0x3C, PIN_OLED_SDA, PIN_OLED_SCL, GEOMETRY_128_64, I2C_ONE, 400000);
}

void DisplayUi::initPanelOnly() {
    pinMode(PIN_USER_BTN, INPUT_PULLUP);
}

void DisplayUi::init() {
    pinMode(PIN_USER_BTN, INPUT_PULLUP);
    delay(50);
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

void DisplayUi::wakeScreen(uint32_t nowMs) {
    lastWakeMs_ = nowMs;
    if (!screenOn_) {
        screenOn_ = true;
        gOled.displayOn();
    }
}

void DisplayUi::sleepScreen() {
    if (screenOn_) {
        screenOn_ = false;
        gOled.displayOff();
    }
}

void DisplayUi::toggleScreen(uint32_t nowMs) {
    if (screenOn_) {
        sleepScreen();
    } else {
        wakeScreen(nowMs);
    }
}

void DisplayUi::tick(uint32_t nowMs) {
    (void)nowMs;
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

void DisplayUi::ignoreUntilButtonRelease() {
    if (digitalRead(PIN_USER_BTN) == LOW) {
        waitForRelease_ = true;
        btnLastDown_ = false;
        longFired_ = false;
        powerHoldAnimActive_ = false;
    }
}

void DisplayUi::renderHoldProgress(
    const char* title,
    const char* hint,
    uint8_t pct,
    uint8_t countdownSec,
    bool isPowerOn) {
    (void)title;
    (void)hint;
    (void)pct;
    (void)countdownSec;
    (void)isPowerOn;
}

void DisplayUi::renderShutdownNotice(const char* title, const char* subtitle) {
    (void)title;
    (void)subtitle;
}

void DisplayUi::powerDownForSleep() {
    sleepScreen();
}

void DisplayUi::renderOta(uint8_t pct, uint32_t received, uint32_t total) {
    (void)pct;
    (void)received;
    (void)total;
}

ButtonEvent DisplayUi::pollButton(uint32_t nowMs) {
    bool down = (digitalRead(PIN_USER_BTN) == LOW);
    if (waitForRelease_) {
        if (!down) {
            waitForRelease_ = false;
            btnLastDown_ = false;
            longFired_ = false;
            powerHoldAnimActive_ = false;
        }
        return ButtonEvent::NONE;
    }

    if (down && !btnLastDown_) {
        btnLastDown_ = true;
        longFired_ = false;
        powerHoldAnimActive_ = false;
        btnDownMs_ = nowMs;
        return ButtonEvent::NONE;
    }

    if (down && btnLastDown_) {
        uint32_t held = nowMs - btnDownMs_;
        if (!longFired_ && held >= KOMPI_BTN_POWER_OFF_MS) {
            longFired_ = true;
            powerHoldAnimActive_ = false;
            return ButtonEvent::POWER_OFF_CONFIRMED;
        }
        if (!longFired_ && held >= KOMPI_BTN_HOLD_ANIM_START_MS) {
            powerHoldAnimActive_ = true;
        }
        return ButtonEvent::NONE;
    }

    if (!down && btnLastDown_) {
        bool wasAnim = powerHoldAnimActive_;
        uint32_t held = nowMs - btnDownMs_;
        btnLastDown_ = false;
        powerHoldAnimActive_ = false;
        if (longFired_) {
            return ButtonEvent::NONE;
        }
        if (wasAnim) {
            return ButtonEvent::POWER_OFF_CANCELLED;
        }
        if (held >= 40) {
            return ButtonEvent::SHORT_PRESS;
        }
    }
    return ButtonEvent::NONE;
}

}  // namespace kompi

#endif  // KOMPI_BOARD_TRACKER_V2
#endif  // ARDUINO
