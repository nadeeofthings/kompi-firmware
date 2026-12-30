#include "ota_manager.h"

#include <cstring>

#ifdef ARDUINO
#include <Arduino.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#endif

namespace kompi {

uint32_t otaCrc32Init() {
    return 0xFFFFFFFFUL;
}

uint32_t otaCrc32Update(uint32_t crc, const uint8_t* data, size_t len) {
    if (!data || len == 0) return crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint8_t b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1UL);
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return crc;
}

uint32_t otaCrc32Final(uint32_t crc) {
    return crc ^ 0xFFFFFFFFUL;
}

uint16_t otaComputeChunkSize(uint16_t negotiatedMtu) {
    // 3-byte ATT Write header + 4-byte OTA offset header = 7 bytes overhead.
    int raw = static_cast<int>(negotiatedMtu) - 7;
    if (raw < 16) raw = 16;
    if (raw > static_cast<int>(KOMPI_OTA_MAX_CHUNK_BYTES)) {
        raw = static_cast<int>(KOMPI_OTA_MAX_CHUNK_BYTES);
    }
    int aligned = (raw / 16) * 16;
    return static_cast<uint16_t>((aligned >= 16) ? aligned : 16);
}

bool otaParseDataFrame(
    const uint8_t* raw,
    size_t rawLen,
    uint32_t& outOffset,
    const uint8_t*& outPayload,
    size_t& outPayloadLen) {
    if (!raw || rawLen <= 4) return false;
    size_t payloadLen = rawLen - 4;
    if (payloadLen > KOMPI_OTA_MAX_CHUNK_BYTES) return false;

    outOffset = static_cast<uint32_t>(raw[0]) |
                (static_cast<uint32_t>(raw[1]) << 8) |
                (static_cast<uint32_t>(raw[2]) << 16) |
                (static_cast<uint32_t>(raw[3]) << 24);
    outPayload = raw + 4;
    outPayloadLen = payloadLen;
    return true;
}

#ifdef ARDUINO

namespace {
portMUX_TYPE gOtaMux = portMUX_INITIALIZER_UNLOCKED;

bool parseHexCrc32(const char* hexStr, uint32_t& outCrc) {
    if (!hexStr || hexStr[0] == '\0') return false;
    char* endPtr = nullptr;
    unsigned long parsed = strtoul(hexStr, &endPtr, 16);
    if (endPtr == hexStr || *endPtr != '\0') return false;
    outCrc = static_cast<uint32_t>(parsed);
    return true;
}
}  // namespace

void OtaManager::init(NotifyFn notifyFn, StateFn stateFn) {
    notifyFn_ = notifyFn;
    stateFn_ = stateFn;
    resetSession(false);
}

void OtaManager::notifyJson(const std::string& json) const {
    if (notifyFn_) {
        notifyFn_(json);
    }
}

void OtaManager::notifyError(const char* code, const char* detail) const {
    JsonDocument doc;
    doc["state"] = "error";
    doc["code"] = code ? code : "unknown";
    if (detail && detail[0] != '\0') {
        doc["detail"] = detail;
    }
    std::string out;
    serializeJson(doc, out);
    notifyJson(out);
}

void OtaManager::clearRing() {
    portENTER_CRITICAL(&gOtaMux);
    ringHead_ = 0;
    ringTail_ = 0;
    ringCount_ = 0;
    ringOverflow_ = false;
    badFrameFlag_ = false;
    portEXIT_CRITICAL(&gOtaMux);
}

void OtaManager::resetSession(bool abortFlashUpdate) {
    bool wasActive = active_;
    if (abortFlashUpdate && active_) {
        Update.abort();
    }
    active_ = false;
    totalSize_ = 0;
    expectedCrc32_ = 0;
    receivedBytes_ = 0;
    crcRunning_ = otaCrc32Init();
    chunksSinceAck_ = 0;
    lastPctLog_ = 255;
    lastActivityMs_ = 0;
    lastResendMs_ = 0;
    clearRing();
    if (wasActive && stateFn_) {
        stateFn_(false);
    }
}

void OtaManager::onControlWrite(const std::string& rawJson, uint16_t currentMtu) {
    JsonDocument doc;
    if (deserializeJson(doc, rawJson) != DeserializationError::Ok || !doc["cmd"].is<const char*>()) {
        portENTER_CRITICAL(&gOtaMux);
        pendingParseErr_ = true;
        portEXIT_CRITICAL(&gOtaMux);
        return;
    }

    String cmdStr = doc["cmd"].as<const char*>();
    cmdStr.toLowerCase();

    portENTER_CRITICAL(&gOtaMux);
    if (cmdStr == "start") {
        uint32_t size = doc["size"].is<uint32_t>() ? doc["size"].as<uint32_t>() : 0;
        uint32_t crc = 0;
        bool crcOk = doc["crc32"].is<const char*>() && parseHexCrc32(doc["crc32"].as<const char*>(), crc);
        if (size == 0 || !crcOk) {
            pendingParseErr_ = true;
        } else {
            pendingCmd_ = CtrlCmd::START;
            pendingSize_ = size;
            pendingCrc32_ = crc;
            pendingMtu_ = (currentMtu >= 23) ? currentMtu : KOMPI_BLE_DEFAULT_MTU;
        }
    } else if (cmdStr == "commit") {
        pendingCmd_ = CtrlCmd::COMMIT;
    } else if (cmdStr == "abort") {
        pendingCmd_ = CtrlCmd::ABORT;
    } else if (cmdStr == "status") {
        pendingCmd_ = CtrlCmd::STATUS;
    } else {
        pendingParseErr_ = true;
    }
    portEXIT_CRITICAL(&gOtaMux);
}

void OtaManager::onDataWrite(const uint8_t* raw, size_t len) {
    uint32_t offset = 0;
    const uint8_t* payload = nullptr;
    size_t payloadLen = 0;
    if (!otaParseDataFrame(raw, len, offset, payload, payloadLen)) {
        portENTER_CRITICAL(&gOtaMux);
        badFrameFlag_ = true;
        portEXIT_CRITICAL(&gOtaMux);
        return;
    }

    portENTER_CRITICAL(&gOtaMux);
    if (ringCount_ >= RING_CAP) {
        ringOverflow_ = true;
    } else {
        ChunkSlot& slot = ring_[ringHead_];
        slot.offset = offset;
        slot.len = static_cast<uint16_t>(payloadLen);
        std::memcpy(slot.data, payload, payloadLen);
        ringHead_ = (ringHead_ + 1) % RING_CAP;
        ++ringCount_;
    }
    portEXIT_CRITICAL(&gOtaMux);
}

void OtaManager::onClientDisconnect() {
    bool wasActive = active_;
    portENTER_CRITICAL(&gOtaMux);
    pendingCmd_ = CtrlCmd::NONE;
    pendingParseErr_ = false;
    portEXIT_CRITICAL(&gOtaMux);
    resetSession(wasActive);
    if (wasActive) {
        Serial.println("[OTA] Aborted due to BLE client disconnect");
    }
}

bool OtaManager::shouldReboot(uint32_t nowMs) const {
    return rebootPending_ && (static_cast<int32_t>(nowMs - rebootAtMs_) >= 0);
}

void OtaManager::poll(uint32_t nowMs) {
    CtrlCmd cmd = CtrlCmd::NONE;
    uint32_t cmdSize = 0;
    uint32_t cmdCrc = 0;
    uint16_t cmdMtu = KOMPI_BLE_DEFAULT_MTU;
    bool parseErr = false;

    portENTER_CRITICAL(&gOtaMux);
    cmd = pendingCmd_;
    cmdSize = pendingSize_;
    cmdCrc = pendingCrc32_;
    cmdMtu = pendingMtu_;
    parseErr = pendingParseErr_;
    pendingCmd_ = CtrlCmd::NONE;
    pendingParseErr_ = false;
    portEXIT_CRITICAL(&gOtaMux);

    if (parseErr) {
        notifyError("bad_command");
    }

    if (cmd == CtrlCmd::ABORT) {
        resetSession(true);
        notifyJson("{\"state\":\"aborted\"}");
        Serial.println("[OTA] Aborted by client");
        return;
    }

    if (cmd == CtrlCmd::START) {
        if (active_) {
            resetSession(true);
        } else {
            clearRing();
        }
        rebootPending_ = false;

        // Pause BLE mesh scan/advertising and LoRa RX BEFORE flash operations / ready ACK
        if (stateFn_) {
            stateFn_(true);
        }

        const esp_partition_t* nextPart = esp_ota_get_next_update_partition(nullptr);
        uint32_t maxSlotSize = nextPart ? static_cast<uint32_t>(nextPart->size) : 0;
        if (maxSlotSize == 0 || cmdSize == 0 || cmdSize > maxSlotSize) {
            Serial.printf("[OTA] Invalid image size %lu (slot max %lu)\n",
                          static_cast<unsigned long>(cmdSize),
                          static_cast<unsigned long>(maxSlotSize));
            if (stateFn_) stateFn_(false);
            notifyError("size_out_of_range");
            return;
        }

        if (!Update.begin(cmdSize, U_FLASH)) {
            Serial.printf("[OTA] Update.begin failed: %s\n", Update.errorString());
            if (stateFn_) stateFn_(false);
            notifyError("begin_failed", Update.errorString());
            return;
        }

        active_ = true;
        totalSize_ = cmdSize;
        expectedCrc32_ = cmdCrc;
        receivedBytes_ = 0;
        crcRunning_ = otaCrc32Init();
        chunkSize_ = otaComputeChunkSize(cmdMtu);
        chunksSinceAck_ = 0;
        lastPctLog_ = 0;
        lastActivityMs_ = nowMs;
        lastResendMs_ = 0;

        JsonDocument doc;
        doc["state"] = "ready";
        doc["chunk_size"] = chunkSize_;
        doc["window"] = KOMPI_OTA_WINDOW_CHUNKS;
        doc["mtu"] = cmdMtu;
        doc["max_size"] = maxSlotSize;
        doc["fw"] = KOMPI_FW_VERSION;
        doc["board"] = KOMPI_BOARD_ID;
        std::string out;
        serializeJson(doc, out);
        notifyJson(out);

        Serial.printf("[OTA] Started: size=%lu crc=%08lX chunk=%u mtu=%u slot=%s\n",
                      static_cast<unsigned long>(totalSize_),
                      static_cast<unsigned long>(expectedCrc32_),
                      static_cast<unsigned>(chunkSize_),
                      static_cast<unsigned>(cmdMtu),
                      nextPart ? nextPart->label : "?");
        return;
    }

    // Drain any buffered data frames when an OTA session is active
    bool overflow = false;
    bool badFrame = false;
    portENTER_CRITICAL(&gOtaMux);
    overflow = ringOverflow_;
    badFrame = badFrameFlag_;
    ringOverflow_ = false;
    badFrameFlag_ = false;
    portEXIT_CRITICAL(&gOtaMux);

    if (active_ && (overflow || badFrame)) {
        clearRing();
        chunksSinceAck_ = 0;
        lastActivityMs_ = nowMs;
        if (lastResendMs_ == 0 || (nowMs - lastResendMs_) >= 50) {
            lastResendMs_ = nowMs;
            JsonDocument doc;
            doc["state"] = "resend";
            doc["expected_offset"] = receivedBytes_;
            std::string out;
            serializeJson(doc, out);
            notifyJson(out);
            Serial.printf("[OTA] Resend requested at %lu (%s)\n",
                          static_cast<unsigned long>(receivedBytes_),
                          overflow ? "ring_overflow" : "bad_frame");
        }
    }

    while (active_) {
        ChunkSlot slot{};
        bool hasSlot = false;
        portENTER_CRITICAL(&gOtaMux);
        if (ringCount_ > 0) {
            slot = ring_[ringTail_];
            ringTail_ = (ringTail_ + 1) % RING_CAP;
            --ringCount_;
            hasSlot = true;
        }
        portEXIT_CRITICAL(&gOtaMux);

        if (!hasSlot) break;

        lastActivityMs_ = nowMs;

        if (slot.offset != receivedBytes_) {
            clearRing();
            chunksSinceAck_ = 0;
            if (lastResendMs_ == 0 || (nowMs - lastResendMs_) >= 50) {
                lastResendMs_ = nowMs;
                JsonDocument doc;
                doc["state"] = "resend";
                doc["expected_offset"] = receivedBytes_;
                std::string out;
                serializeJson(doc, out);
                notifyJson(out);
                Serial.printf("[OTA] Offset mismatch got=%lu exp=%lu -> resend\n",
                              static_cast<unsigned long>(slot.offset),
                              static_cast<unsigned long>(receivedBytes_));
            }
            break;
        }

        if ((receivedBytes_ + slot.len) > totalSize_) {
            resetSession(true);
            notifyError("size_overflow");
            return;
        }

        size_t written = Update.write(slot.data, slot.len);
        if (written != slot.len) {
            const char* err = Update.errorString();
            Serial.printf("[OTA] Flash write failed at %lu: %s\n",
                          static_cast<unsigned long>(receivedBytes_), err);
            resetSession(true);
            notifyError("write_failed", err);
            return;
        }

        crcRunning_ = otaCrc32Update(crcRunning_, slot.data, slot.len);
        receivedBytes_ += slot.len;
        ++chunksSinceAck_;

        if (chunksSinceAck_ >= KOMPI_OTA_WINDOW_CHUNKS || receivedBytes_ == totalSize_) {
            chunksSinceAck_ = 0;
            uint8_t pct = static_cast<uint8_t>((static_cast<uint64_t>(receivedBytes_) * 100ULL) / totalSize_);
            if (pct >= lastPctLog_ + 25 || pct == 100) {
                lastPctLog_ = pct;
                Serial.printf("[OTA] Progress: %u%% (%lu/%lu B)\n",
                              static_cast<unsigned>(pct),
                              static_cast<unsigned long>(receivedBytes_),
                              static_cast<unsigned long>(totalSize_));
            }
            JsonDocument doc;
            doc["state"] = "progress";
            doc["received"] = receivedBytes_;
            doc["total"] = totalSize_;
            doc["pct"] = pct;
            std::string out;
            serializeJson(doc, out);
            notifyJson(out);
        }
    }

    if (cmd == CtrlCmd::STATUS) {
        JsonDocument doc;
        if (active_ && totalSize_ > 0) {
            lastActivityMs_ = nowMs;
            uint8_t pct = static_cast<uint8_t>((static_cast<uint64_t>(receivedBytes_) * 100ULL) / totalSize_);
            doc["state"] = "progress";
            doc["received"] = receivedBytes_;
            doc["total"] = totalSize_;
            doc["pct"] = pct;
            Serial.printf("[OTA] Status query: %u%% (%lu/%lu B)\n",
                          static_cast<unsigned>(pct),
                          static_cast<unsigned long>(receivedBytes_),
                          static_cast<unsigned long>(totalSize_));
        } else {
            doc["state"] = "idle";
            doc["fw"] = KOMPI_FW_VERSION;
            doc["board"] = KOMPI_BOARD_ID;
        }
        std::string out;
        serializeJson(doc, out);
        notifyJson(out);
    }

    if (cmd == CtrlCmd::COMMIT) {
        if (!active_) {
            notifyError("not_active");
            return;
        }
        if (receivedBytes_ != totalSize_) {
            JsonDocument doc;
            doc["state"] = "error";
            doc["code"] = "incomplete";
            doc["received"] = receivedBytes_;
            doc["total"] = totalSize_;
            std::string out;
            serializeJson(doc, out);
            resetSession(true);
            notifyJson(out);
            return;
        }

        uint32_t actualCrc = otaCrc32Final(crcRunning_);
        if (actualCrc != expectedCrc32_) {
            char expHex[12], actHex[12];
            snprintf(expHex, sizeof(expHex), "%08lX", static_cast<unsigned long>(expectedCrc32_));
            snprintf(actHex, sizeof(actHex), "%08lX", static_cast<unsigned long>(actualCrc));
            Serial.printf("[OTA] CRC mismatch: expected=%s actual=%s\n", expHex, actHex);
            JsonDocument doc;
            doc["state"] = "error";
            doc["code"] = "crc_mismatch";
            doc["expected"] = expHex;
            doc["actual"] = actHex;
            std::string out;
            serializeJson(doc, out);
            resetSession(true);
            notifyJson(out);
            return;
        }

        if (!Update.end(true)) {
            const char* err = Update.errorString();
            Serial.printf("[OTA] Update.end failed: %s\n", err);
            resetSession(true);
            notifyError("end_failed", err);
            return;
        }

        char crcHex[12];
        snprintf(crcHex, sizeof(crcHex), "%08lX", static_cast<unsigned long>(actualCrc));
        uint32_t finalBytes = receivedBytes_;
        resetSession(false);
        rebootPending_ = true;
        rebootAtMs_ = nowMs + 450;

        JsonDocument doc;
        doc["state"] = "done";
        doc["received"] = finalBytes;
        doc["crc32"] = crcHex;
        std::string out;
        serializeJson(doc, out);
        notifyJson(out);
        Serial.printf("[OTA] Success (%lu B, CRC32=%s). Reboot scheduled.\n",
                      static_cast<unsigned long>(finalBytes), crcHex);
        return;
    }

    if (active_ && (nowMs - lastActivityMs_) >= KOMPI_OTA_INACTIVITY_MS) {
        uint32_t rec = receivedBytes_;
        Serial.printf("[OTA] Timeout after %lu ms at %lu bytes\n",
                      static_cast<unsigned long>(KOMPI_OTA_INACTIVITY_MS),
                      static_cast<unsigned long>(rec));
        resetSession(true);
        JsonDocument doc;
        doc["state"] = "error";
        doc["code"] = "timeout";
        doc["received"] = rec;
        std::string out;
        serializeJson(doc, out);
        notifyJson(out);
    }
}

#endif  // ARDUINO

}  // namespace kompi
