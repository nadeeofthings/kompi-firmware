#include "status_led.h"

#include "config.h"

namespace kompi {

void StatusLed::updateBattery(uint8_t batteryPct, uint16_t vbatMv) {
    if (vbatMv == 0) {
        return;
    }
    if (!lowBattery_ && batteryPct <= KOMPI_LOW_BAT_ON_PCT) {
        lowBattery_ = true;
    } else if (lowBattery_ && batteryPct >= KOMPI_LOW_BAT_OFF_PCT) {
        lowBattery_ = false;
    }
}

bool StatusLed::evaluate(uint32_t nowMs, LedLinkState linkState, bool otaActive) const {
    if (otaActive) {
        return ((nowMs / KOMPI_LED_OTA_HALF_PERIOD_MS) % 2UL) == 0UL;
    }

    const uint32_t phase = nowMs % KOMPI_LED_CYCLE_MS;

    bool linkOn = false;
    switch (linkState) {
        case LedLinkState::BLE_ACTIVE:
            // 1 short blip (120 ms)
            linkOn = (phase < 120UL);
            break;
        case LedLinkState::LORA_ACTIVE:
            // 2 medium blinks (180 ms ON, 150 ms OFF, 180 ms ON)
            linkOn = (phase < 180UL) || (phase >= 330UL && phase < 510UL);
            break;
        case LedLinkState::NO_SIGNAL:
        default:
            // 1 long pulse (1000 ms ON)
            linkOn = (phase < 1000UL);
            break;
    }

    bool lowBatOn = false;
    if (lowBattery_) {
        // Triple-flicker overlay in the second half of every 3s cycle
        lowBatOn = (phase >= 1700UL && phase < 1750UL) ||
                   (phase >= 1820UL && phase < 1870UL) ||
                   (phase >= 1940UL && phase < 1990UL);
    }

    return linkOn || lowBatOn;
}

}  // namespace kompi
