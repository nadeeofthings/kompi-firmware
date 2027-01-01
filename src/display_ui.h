#pragma once

#include <stdint.h>
#include "tracker_engine.h"

namespace kompi {

enum class ButtonEvent : uint8_t {
    NONE                = 0,
    SHORT_PRESS         = 1,
    POWER_OFF_CONFIRMED = 2,
    POWER_OFF_CANCELLED = 3,
};

class DisplayUi {
public:
    void initPanelOnly();
    void init();
    bool isDetected() const { return detected_; }
    uint8_t lastProbeError() const { return probeErr_; }
    void scanI2c(uint8_t& outFoundAddr);
    void wakeScreen(uint32_t nowMs);
    void sleepScreen();
    void toggleScreen(uint32_t nowMs);
    void tick(uint32_t nowMs);
    bool isScreenOn() const { return screenOn_; }
    void ignoreUntilButtonRelease();
    bool isPowerOffHoldActive() const { return powerHoldAnimActive_; }
    uint32_t powerOffHoldElapsedMs(uint32_t nowMs) const {
        return powerHoldAnimActive_ ? (nowMs - btnDownMs_) : 0;
    }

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
    void renderHoldProgress(
        const char* title,
        const char* hint,
        uint8_t pct,
        uint8_t countdownSec,
        bool isPowerOn);
    void renderShutdownNotice(const char* title, const char* subtitle);
    void powerDownForSleep();

    ButtonEvent pollButton(uint32_t nowMs);

private:
    bool     detected_            = false;
    uint8_t  probeErr_            = 0xFF;
    bool     panelInitialized_    = false;
    bool     screenOn_            = true;
    bool     otaScreenActive_     = false;
    uint32_t lastWakeMs_          = 0;
    bool     btnLastDown_         = false;
    bool     longFired_           = false;
    bool     powerHoldAnimActive_ = false;
    bool     waitForRelease_      = false;
    uint32_t btnDownMs_           = 0;
};

}  // namespace kompi
