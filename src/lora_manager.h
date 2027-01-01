#pragma once

#include <stdint.h>
#include "protocol.h"

namespace kompi {

enum class LoraRadioState : uint8_t {
    IDLE = 0,
    RX_LISTENING = 1,
    TX_IN_PROGRESS = 2,
};

struct LoraStats {
    bool     initialized = false;
    uint32_t txOk        = 0;
    uint32_t txFail      = 0;
    int16_t  lastTxRc    = 0;
    uint32_t rxOk        = 0;
    uint32_t rxCrcErr    = 0;
    uint32_t rxDecodeErr = 0;
    uint32_t dio1Irqs    = 0;
    int16_t  lastRxRc    = 0;
    int16_t  lastRssi    = 0;
    float    lastSnr     = 0.0f;
    uint32_t lastRxMs    = 0;
};

class LoraManager {
public:
    bool init(uint32_t freqHz, int8_t txPowerDbm);
    void reconfigure(uint32_t freqHz, int8_t txPowerDbm);

    /// Enable or disable continuous RX listening (powers GC1109 FEM on/off automatically).
    void setRxEnabled(bool enable);

    /// Queue non-blocking LoRa TX of a 27-byte MeshPacket.
    bool transmitPacket(const MeshPacket& pkt);

    /// Poll DIO1 events; returns true if a valid MeshPacket was received.
    bool poll(uint16_t expectedNetId, MeshPacket& outPkt, int16_t& outRssi, float& outSnr);

    /// Blocking RX noise-floor + TX self-test verifying SX1262 + GC1109 + DIO1 end-to-end.
    bool runHardwareSelfTest(
        float& outNoiseFloorRssi,
        int16_t& outTxResult,
        uint32_t& outTxDurationMs,
        const MeshPacket& testPkt);

    /// Put SX1262 to sleep and power down GC1109 FEM completely.
    void sleepAndPowerDownFem();

    /// Put SX1262 into cold sleep, power down FEM, and end SPI before ESP32 deep sleep.
    void deepSleep();

    LoraRadioState state() const { return state_; }
    const char*    stateString() const;
    LoraStats      stats() const { return stats_; }

private:
    void femPowerRx();
    void femPowerTx();
    void femPowerOff();
    void startRxInternal();

    bool           initialized_ = false;
    bool           wantRx_      = false;
    LoraRadioState state_       = LoraRadioState::IDLE;
    uint32_t       freqHz_      = 916800000UL;
    int8_t         txPowerDbm_  = 22;
    uint32_t       txStartMs_   = 0;
    LoraStats      stats_{};
};

}  // namespace kompi
