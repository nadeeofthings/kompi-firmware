#include "power_battery.h"

#ifdef ARDUINO
#include <Arduino.h>
#include "board_pins.h"

namespace kompi {

void PowerBattery::init() {
    pinMode(PIN_VEXT_CTRL, OUTPUT);
#if !defined(KOMPI_VGNSS_SHARED_VEXT)
    pinMode(PIN_VGNSS_CTRL, OUTPUT);
#endif

#if defined(KOMPI_ADC_USE_PULLUP)
    pinMode(PIN_ADC_CTRL, INPUT_PULLDOWN);
#else
    pinMode(PIN_ADC_CTRL, OUTPUT);
    digitalWrite(PIN_ADC_CTRL, LOW);
#endif

    // Turn on Vext (and VGNSS on legacy V4) before initializing GNSS / display
    setVext(true);
#if !defined(KOMPI_VGNSS_SHARED_VEXT)
    setVgnss(true);
#endif
    delay(80);

    analogReadResolution(12);
#if defined(KOMPI_BOARD_TRACKER_V2)
    analogSetPinAttenuation(PIN_VBAT_READ, ADC_2_5db);
#else
    analogSetPinAttenuation(PIN_VBAT_READ, ADC_11db);
#endif

    sampleBattery();
}

void PowerBattery::setVext(bool on) {
    digitalWrite(PIN_VEXT_CTRL, on ? KOMPI_VEXT_ON_LEVEL : KOMPI_VEXT_OFF_LEVEL);
}

void PowerBattery::setVgnss(bool on) {
#if defined(KOMPI_VGNSS_SHARED_VEXT)
    setVext(on);
#else
    digitalWrite(PIN_VGNSS_CTRL, on ? LOW : HIGH);
#endif
}

uint8_t PowerBattery::mvToPercent(uint16_t mv) {
    // Single-cell LiPo piecewise linear discharge curve (mV -> %)
    struct Pt { uint16_t mv; uint8_t pct; };
    static const Pt curve[] = {
        {4200, 100}, {4130, 95}, {4060, 88}, {3980, 78},
        {3900, 66},  {3820, 50}, {3760, 35}, {3700, 20},
        {3600, 10},  {3450, 3},  {3300, 0}
    };
    if (mv >= curve[0].mv) return 100;
    constexpr size_t N = sizeof(curve) / sizeof(curve[0]);
    if (mv <= curve[N - 1].mv) return 0;

    for (size_t i = 0; i + 1 < N; ++i) {
        if (mv >= curve[i + 1].mv) {
            uint16_t hiMv = curve[i].mv;
            uint16_t loMv = curve[i + 1].mv;
            uint8_t hiPct = curve[i].pct;
            uint8_t loPct = curve[i + 1].pct;
            return static_cast<uint8_t>(
                loPct + ((static_cast<uint32_t>(mv - loMv) * (hiPct - loPct)) / (hiMv - loMv)));
        }
    }
    return 0;
}

BatteryStatus PowerBattery::sampleBattery() {
#if defined(KOMPI_ADC_USE_PULLUP)
    pinMode(PIN_ADC_CTRL, INPUT_PULLUP);
    delay(10);
#else
    digitalWrite(PIN_ADC_CTRL, HIGH);
    delay(5);
#endif

    uint32_t sumMv = 0;
    constexpr int SAMPLES = 16;
    for (int i = 0; i < SAMPLES; ++i) {
        sumMv += analogReadMilliVolts(PIN_VBAT_READ);
    }

#if defined(KOMPI_ADC_USE_PULLUP)
    pinMode(PIN_ADC_CTRL, INPUT_PULLDOWN);
#else
    digitalWrite(PIN_ADC_CTRL, LOW);
#endif

    // Voltage divider: 390k (top) / 100k (bottom) -> VBAT = VADC * 4.9
    float avgAdcMv = static_cast<float>(sumMv) / static_cast<float>(SAMPLES);
    uint16_t vbatMv = static_cast<uint16_t>(avgAdcMv * 4.9f + 0.5f);

    last_.vbatMv = vbatMv;
    last_.percent = mvToPercent(vbatMv);
    return last_;
}

}  // namespace kompi
#endif
