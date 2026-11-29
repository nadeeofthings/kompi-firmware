#pragma once

#include <stdint.h>

namespace kompi {

enum class LedLinkState : uint8_t {
    NO_SIGNAL   = 0,
    BLE_ACTIVE  = 1,
    LORA_ACTIVE = 2,
};

class StatusLed {
public:
    /// Update latched low-battery indicator using hysteresis (ON <= 20%, OFF >= 25%).
    void updateBattery(uint8_t batteryPct, uint16_t vbatMv);

    bool isLowBattery() const { return lowBattery_; }

    /// Evaluate whether the white status LED should be ON at nowMs.
    bool evaluate(uint32_t nowMs, LedLinkState linkState, bool otaActive) const;

private:
    bool lowBattery_ = false;
};

}  // namespace kompi
