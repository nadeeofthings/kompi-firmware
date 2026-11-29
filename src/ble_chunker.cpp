#include "ble_chunker.h"

#include <algorithm>

namespace kompi {

bool splitIntoChunks(
    uint8_t msgId,
    const std::string& payload,
    uint16_t mtu,
    std::vector<std::vector<uint8_t>>& outChunks) {
    outChunks.clear();

    // ATT notification carries up to (MTU - 3) bytes; minimum BLE MTU is 23 (20 bytes payload).
    uint16_t attPayload = (mtu >= 23) ? static_cast<uint16_t>(mtu - 3) : 20;
    if (attPayload > 512) {
        attPayload = 512;
    }
    if (attPayload <= BLE_CHUNK_HEADER_SIZE) {
        return false;
    }
    size_t maxSlice = static_cast<size_t>(attPayload - BLE_CHUNK_HEADER_SIZE);

    if (payload.empty()) {
        std::vector<uint8_t> chunk(BLE_CHUNK_HEADER_SIZE);
        chunk[0] = msgId;
        chunk[1] = 0;
        chunk[2] = 1;
        outChunks.push_back(std::move(chunk));
        return true;
    }

    size_t total = (payload.size() + maxSlice - 1) / maxSlice;
    if (total > 255) {
        return false;
    }

    outChunks.reserve(total);
    for (size_t idx = 0; idx < total; ++idx) {
        size_t offset = idx * maxSlice;
        size_t sliceLen = std::min(maxSlice, payload.size() - offset);
        std::vector<uint8_t> chunk;
        chunk.reserve(BLE_CHUNK_HEADER_SIZE + sliceLen);
        chunk.push_back(msgId);
        chunk.push_back(static_cast<uint8_t>(idx));
        chunk.push_back(static_cast<uint8_t>(total));
        chunk.insert(
            chunk.end(),
            reinterpret_cast<const uint8_t*>(payload.data() + offset),
            reinterpret_cast<const uint8_t*>(payload.data() + offset + sliceLen));
        outChunks.push_back(std::move(chunk));
    }
    return true;
}

void ChunkReassembler::reset() {
    currentMsgId_ = -1;
    totalChunks_ = 0;
    parts_.clear();
    received_.clear();
    receivedCount_ = 0;
}

bool ChunkReassembler::feed(const uint8_t* data, size_t len, std::string& outCompleted) {
    if (!data || len < BLE_CHUNK_HEADER_SIZE) {
        return false;
    }
    uint8_t msgId = data[0];
    uint8_t idx = data[1];
    uint8_t total = data[2];
    if (total == 0 || idx >= total) {
        return false;
    }

    if (static_cast<int>(msgId) != currentMsgId_ || total != totalChunks_) {
        currentMsgId_ = static_cast<int>(msgId);
        totalChunks_ = total;
        parts_.assign(total, {});
        received_.assign(total, false);
        receivedCount_ = 0;
    }

    if (!received_[idx]) {
        received_[idx] = true;
        ++receivedCount_;
    }
    parts_[idx].assign(data + BLE_CHUNK_HEADER_SIZE, data + len);

    if (receivedCount_ < totalChunks_) {
        return false;
    }

    outCompleted.clear();
    for (uint8_t i = 0; i < totalChunks_; ++i) {
        if (!received_[i]) {
            return false;
        }
        outCompleted.append(reinterpret_cast<const char*>(parts_[i].data()), parts_[i].size());
    }
    reset();
    return true;
}

}  // namespace kompi
