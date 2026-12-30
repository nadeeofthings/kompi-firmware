#pragma once

#include <stdint.h>
#include "tracker_engine.h"

namespace kompi {

struct GpsStats {
    uint32_t rxBytes          = 0;
    uint32_t charsProcessed   = 0;
    uint32_t sentencesWithFix = 0;
    uint32_t failedChecksums  = 0;
    uint32_t lastByteMs       = 0;
    char     lastNmea[96]     = {0};
};

class GpsManager {
public:
    void init();
    void poll();
    void seedEpochMs(uint64_t epochMs);
    void setRawEcho(bool enable) { rawEcho_ = enable; }
    bool rawEcho() const { return rawEcho_; }

    GpsFix   currentFix() const;
    GpsStats stats() const { return stats_; }

private:
    bool     rtcSynced_      = false;
    bool     hasFix_         = false;
    bool     hasAlt_         = false;
    bool     rawEcho_        = false;
    double   lastLat_        = 0.0;
    double   lastLon_        = 0.0;
    double   lastAltM_       = 0.0;
    uint8_t  lastSats_       = 0;
    char     lineBuf_[96]    = {0};
    size_t   lineLen_        = 0;
    GpsStats stats_{};
};

}  // namespace kompi
