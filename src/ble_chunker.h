#pragma once

#include <stdint.h>
#include <string>
#include <vector>

namespace kompi {

constexpr size_t BLE_CHUNK_HEADER_SIZE = 3;

/// Split a UTF-8 JSON payload into MTU-safe GATT notification chunks:
/// [msg_id (1B), chunk_idx (1B), total_chunks (1B), payload_slice...]
bool splitIntoChunks(
    uint8_t msgId,
    const std::string& payload,
    uint16_t mtu,
    std::vector<std::vector<uint8_t>>& outChunks);

/// Helper for unit tests (and reference reassembly) to reconstruct payloads from BLE chunks.
class ChunkReassembler {
public:
    bool feed(const uint8_t* data, size_t len, std::string& outCompleted);
    void reset();

private:
    int currentMsgId_ = -1;
    uint8_t totalChunks_ = 0;
    std::vector<std::vector<uint8_t>> parts_;
    std::vector<bool> received_;
    uint8_t receivedCount_ = 0;
};

}  // namespace kompi
