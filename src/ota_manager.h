#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string>

#include "config.h"

namespace kompi {

/// Pure IEEE 802.3 CRC-32 helpers (usable in both ESP32 firmware and host-native tests).
uint32_t otaCrc32Init();
uint32_t otaCrc32Update(uint32_t crc, const uint8_t* data, size_t len);
uint32_t otaCrc32Final(uint32_t crc);

/// Compute optimal OTA payload chunk size aligned to 16 bytes for a negotiated ATT MTU.
uint16_t otaComputeChunkSize(uint16_t negotiatedMtu);

/// Parse a binary OTA data frame: [offset_le32 (4B)] + [payload (1..KOMPI_OTA_MAX_CHUNK_BYTES B)].
bool otaParseDataFrame(
    const uint8_t* raw,
    size_t rawLen,
    uint32_t& outOffset,
    const uint8_t*& outPayload,
    size_t& outPayloadLen);

#ifdef ARDUINO

class OtaManager {
public:
    using NotifyFn = void (*)(const std::string& statusJson);
    using StateFn  = void (*)(bool otaActive);

    void init(NotifyFn notifyFn, StateFn stateFn = nullptr);

    /// Called from NimBLE characteristic write callbacks (must NOT perform Flash/Update writes).
    void onControlWrite(const std::string& rawJson, uint16_t currentMtu);
    void onDataWrite(const uint8_t* raw, size_t len);

    /// Called from main Arduino loop() to safely run Update.* and send progress/error notifications.
    void poll(uint32_t nowMs);

    /// Abort cleanly if phone disconnects before commit.
    void onClientDisconnect();

    bool isActive() const { return active_; }
    bool shouldReboot(uint32_t nowMs) const;
    uint32_t receivedBytes() const { return receivedBytes_; }
    uint32_t totalSize() const { return totalSize_; }
    uint8_t progressPct() const {
        if (!active_ || totalSize_ == 0) return 0;
        return static_cast<uint8_t>((static_cast<uint64_t>(receivedBytes_) * 100ULL) / totalSize_);
    }

private:
    static constexpr size_t RING_CAP = 16;

    enum class CtrlCmd : uint8_t {
        NONE   = 0,
        START  = 1,
        COMMIT = 2,
        ABORT  = 3,
        STATUS = 4,
    };

    struct ChunkSlot {
        uint32_t offset = 0;
        uint16_t len    = 0;
        uint8_t  data[KOMPI_OTA_MAX_CHUNK_BYTES]{};
    };

    void notifyJson(const std::string& json) const;
    void notifyError(const char* code, const char* detail = nullptr) const;
    void resetSession(bool abortFlashUpdate);
    void clearRing();

    NotifyFn  notifyFn_          = nullptr;
    StateFn   stateFn_           = nullptr;

    // Pending control command from NimBLE callback -> loop()
    CtrlCmd   pendingCmd_        = CtrlCmd::NONE;
    uint32_t  pendingSize_       = 0;
    uint32_t  pendingCrc32_      = 0;
    uint16_t  pendingMtu_        = KOMPI_BLE_DEFAULT_MTU;
    bool      pendingParseErr_   = false;

    // Ring buffer of binary firmware chunks from NimBLE callback -> loop()
    ChunkSlot ring_[RING_CAP]{};
    size_t    ringHead_          = 0;
    size_t    ringTail_          = 0;
    size_t    ringCount_         = 0;
    bool      ringOverflow_      = false;
    bool      badFrameFlag_      = false;

    // Active OTA flash state (owned exclusively by loop())
    bool      active_            = false;
    uint32_t  totalSize_         = 0;
    uint32_t  expectedCrc32_     = 0;
    uint32_t  receivedBytes_     = 0;
    uint32_t  crcRunning_        = 0;
    uint16_t  chunkSize_         = 16;
    uint8_t   chunksSinceAck_    = 0;
    uint8_t   lastPctLog_        = 255;
    uint32_t  lastActivityMs_    = 0;
    uint32_t  lastResendMs_      = 0;
    bool      rebootPending_     = false;
    uint32_t  rebootAtMs_        = 0;
};

#endif  // ARDUINO

}  // namespace kompi
