#include "gps_manager.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <TinyGPS++.h>
#include <cstring>
#include <sys/time.h>
#include "board_pins.h"
#include "config.h"

namespace kompi {

namespace {
TinyGPSPlus gGps;

// Howard Hinnant civil-from-days algorithm: days since 1970-01-01
int64_t daysFromCivil(int32_t y, uint32_t m, uint32_t d) {
    y -= (m <= 2) ? 1 : 0;
    int32_t era = (y >= 0 ? y : y - 399) / 400;
    uint32_t yoe = static_cast<uint32_t>(y - era * 400);
    uint32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return static_cast<int64_t>(era) * 146097 + static_cast<int64_t>(doe) - 719468;
}

uint64_t gpsUtcToEpochMs(uint16_t year, uint8_t month, uint8_t day,
                         uint8_t hour, uint8_t minute, uint8_t second, uint8_t centisecond) {
    int64_t days = daysFromCivil(static_cast<int32_t>(year), month, day);
    int64_t secs = days * 86400LL +
                   static_cast<int64_t>(hour) * 3600LL +
                   static_cast<int64_t>(minute) * 60LL +
                   static_cast<int64_t>(second);
    if (secs < 0) return 0;
    return static_cast<uint64_t>(secs) * 1000ULL + static_cast<uint64_t>(centisecond) * 10ULL;
}

void setEsp32RtcMs(uint64_t epochMs) {
    struct timeval tv;
    tv.tv_sec = static_cast<time_t>(epochMs / 1000ULL);
    tv.tv_usec = static_cast<suseconds_t>((epochMs % 1000ULL) * 1000ULL);
    settimeofday(&tv, nullptr);
}

uint64_t getEsp32RtcMs() {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    if (tv.tv_sec < 1700000000L) {
        return 0;
    }
    return static_cast<uint64_t>(tv.tv_sec) * 1000ULL + static_cast<uint64_t>(tv.tv_usec / 1000ULL);
}
}  // namespace

void GpsManager::init() {
#if defined(KOMPI_BOARD_TRACKER_V2)
    pinMode(PIN_GPS_PPS, INPUT);
    pinMode(PIN_GPS_RST, OUTPUT);
    digitalWrite(PIN_GPS_RST, LOW);
    delay(20);
    digitalWrite(PIN_GPS_RST, HIGH);
    delay(80);
#endif
    Serial1.begin(KOMPI_GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
}

void GpsManager::seedEpochMs(uint64_t epochMs) {
    if (epochMs < 1700000000000ULL) return;
    if (!rtcSynced_) {
        setEsp32RtcMs(epochMs);
        rtcSynced_ = true;
    }
}

void GpsManager::poll() {
    while (Serial1.available() > 0) {
        int raw = Serial1.read();
        if (raw < 0) break;
        char c = static_cast<char>(raw);
        ++stats_.rxBytes;
        stats_.lastByteMs = millis();

        if (c == '\r') continue;
        if (c == '\n') {
            if (lineLen_ > 0) {
                lineBuf_[lineLen_] = '\0';
                std::memcpy(stats_.lastNmea, lineBuf_, sizeof(stats_.lastNmea));
                if (rawEcho_) {
                    Serial.printf("[GPS-NMEA] %s\n", stats_.lastNmea);
                }
                lineLen_ = 0;
            }
        } else if (lineLen_ + 1 < sizeof(lineBuf_)) {
            lineBuf_[lineLen_++] = c;
        }

        gGps.encode(c);
    }

    stats_.charsProcessed = gGps.charsProcessed();
    stats_.sentencesWithFix = gGps.sentencesWithFix();
    stats_.failedChecksums = gGps.failedChecksum();

    if (gGps.satellites.isValid()) {
        lastSats_ = static_cast<uint8_t>(gGps.satellites.value());
    }

    if (gGps.location.isValid() && gGps.location.age() < 10000) {
        hasFix_ = true;
        lastLat_ = gGps.location.lat();
        lastLon_ = gGps.location.lng();
    } else if (gGps.location.age() > 30000) {
        hasFix_ = false;
    }

    if (gGps.altitude.isValid() && gGps.altitude.age() < 10000) {
        hasAlt_ = true;
        lastAltM_ = gGps.altitude.meters();
    } else if (gGps.altitude.age() > 30000) {
        hasAlt_ = false;
    }

    if (gGps.date.isValid() && gGps.time.isValid() &&
        gGps.date.year() >= 2024 && gGps.time.isUpdated()) {
        uint64_t ms = gpsUtcToEpochMs(
            gGps.date.year(), gGps.date.month(), gGps.date.day(),
            gGps.time.hour(), gGps.time.minute(), gGps.time.second(),
            gGps.time.centisecond());
        if (ms > 1700000000000ULL) {
            setEsp32RtcMs(ms);
            rtcSynced_ = true;
        }
    }
}

GpsFix GpsManager::currentFix() const {
    GpsFix fix{};
    fix.valid = hasFix_;
    fix.lat = lastLat_;
    fix.lon = lastLon_;
    fix.sats = lastSats_;
    fix.timestampMs = rtcSynced_ ? getEsp32RtcMs() : 0;
    fix.altValid = hasAlt_;
    fix.altM = lastAltM_;
    return fix;
}

}  // namespace kompi
#endif
