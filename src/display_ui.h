#pragma once

#include <stdint.h>
#include "tracker_engine.h"

namespace kompi {

enum class ButtonEvent : uint8_t {
    NONE = 0,
    SHORT_PRESS = 1,
    LONG_PRESS_3S = 2,
};

class DisplayUi {
public:
    void init();
    bool isDetected() const { return detected_; }
    uint8_t lastProbeError() const { return probeErr_; }
    void scanI2c(uint8_t& outFoundAddr);
    void wakeScreen(uint32_t nowMs);
    void sleepScreen();
    void toggleScreen(uint32_t nowMs);
    void tick(uint32_t nowMs);
    bool isScreenOn() const { return screenOn_; }

    void render(
        const char* deviceName,
        DeviceRole role,
        uint16_t netId,
        const GpsFix& gps,
        uint8_t batteryPct,
        uint16_t vbatMv,
        const PeerCounts& counts,
        const char* loraState,
        bool phoneConnected);

    void renderOta(uint8_t pct, uint32_t received, uint32_t total);

    ButtonEvent pollButton(uint32_t nowMs);

private:
    bool     detected_        = false;
    uint8_t  probeErr_        = 0xFF;
    bool     screenOn_        = true;
    bool     otaScreenActive_ = false;
    uint32_t lastWakeMs_      = 0;
    bool     btnLastDown_     = false;
    bool     longFired_       = false;
    uint32_t btnDownMs_       = 0;
};

}  // namespace kompi
