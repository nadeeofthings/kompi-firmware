#pragma once

#include <stdint.h>

namespace kompi {

struct BatteryStatus {
    uint16_t vbatMv  = 0;
    uint8_t  percent = 0;
};

class PowerBattery {
public:
    void init();
    void setVext(bool on);
    void setVgnss(bool on);
    BatteryStatus sampleBattery();
    BatteryStatus lastBattery() const { return last_; }

private:
    static uint8_t mvToPercent(uint16_t mv);
    BatteryStatus last_{};
};

}  // namespace kompi
