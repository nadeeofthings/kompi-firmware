#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ble_chunker.h"
#include "config.h"
#include "ota_manager.h"
#include "protocol.h"
#include "status_led.h"
#include "tracker_engine.h"

namespace {

void testPacketCodecAndValidation() {
    assert(kompi::MESH_PACKET_SIZE == 27);

    kompi::MeshPacket tx{};
    tx.magic_ver = kompi::PKT_MAGIC_TELEMETRY;
    tx.setTtl(4);
    tx.setFlags(false, true, false, true);
    tx.seq = 42;
    const uint8_t mac[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
    std::memcpy(tx.node_id, mac, 6);
    tx.lat_e6 = -27469771;   // -27.469771
    tx.lon_e6 = 153025124;   // 153.025124
    tx.alt_half_m = kompi::altitudeMetersToHalfMeters(42.5);
    tx.battery = 87;
    tx.ts_sec = 1764240000U;
    tx.net_id = 0x4B50;

    uint8_t wire[kompi::MESH_PACKET_SIZE];
    kompi::encodePacket(tx, wire);

    kompi::MeshPacket rx{};
    assert(kompi::decodeAndValidatePacket(wire, sizeof(wire), 0x4B50, rx));
    assert(rx.magic_ver == kompi::PKT_MAGIC_TELEMETRY);
    assert(rx.ttl() == 4);
    assert(!rx.isMaster());
    assert(rx.isGpsValid());
    assert(!rx.isViaLora());
    assert(rx.isAltValid());
    assert(rx.seq == 42);
    assert(std::memcmp(rx.node_id, mac, 6) == 0);
    assert(rx.lat_e6 == -27469771);
    assert(rx.lon_e6 == 153025124);
    assert(rx.alt_half_m == 85);
    assert(std::fabs(kompi::halfMetersToAltitudeMeters(rx.alt_half_m) - 42.5) < 0.01);
    assert(rx.battery == 87);
    assert(rx.ts_sec == 1764240000U);
    assert(rx.net_id == 0x4B50);

    // Boundary & sign-extension roundtrips (lat, lon, altitude 0.5m steps + clamp)
    kompi::MeshPacket ext{};
    ext.magic_ver = kompi::PKT_MAGIC_MASTER_BEACON;
    ext.setTtl(2);
    ext.setFlags(true, true, true, true);
    ext.seq = 99;
    std::memcpy(ext.node_id, mac, 6);
    ext.lat_e6 = -90000000;
    ext.lon_e6 = -180000000;
    ext.alt_half_m = kompi::altitudeMetersToHalfMeters(-430.5);  // Dead Sea
    ext.battery = 100;
    ext.net_id = 0x4B50;
    kompi::encodePacket(ext, wire);
    assert(kompi::decodeAndValidatePacket(wire, sizeof(wire), 0x4B50, rx));
    assert(rx.lat_e6 == -90000000);
    assert(rx.lon_e6 == -180000000);
    assert(rx.alt_half_m == -861);
    assert(std::fabs(kompi::halfMetersToAltitudeMeters(rx.alt_half_m) - (-430.5)) < 0.01);
    assert(rx.battery == 100);

    ext.setFlags(true, true, false, false);
    ext.lat_e6 = 90000000;
    ext.lon_e6 = 180000000;
    ext.alt_half_m = 0;
    ext.battery = 0;
    kompi::encodePacket(ext, wire);
    assert(kompi::decodeAndValidatePacket(wire, sizeof(wire), 0x4B50, rx));
    assert(!rx.isAltValid());
    assert(rx.lat_e6 == 90000000);
    assert(rx.lon_e6 == 180000000);
    assert(rx.battery == 0);

    assert(kompi::altitudeMetersToHalfMeters(8849.0) == 17698);
    assert(kompi::altitudeMetersToHalfMeters(0.0) == 0);
    assert(kompi::altitudeMetersToHalfMeters(20000.0) == 32767);
    assert(kompi::altitudeMetersToHalfMeters(-20000.0) == -32768);
    assert(std::fabs(kompi::halfMetersToAltitudeMeters(32767) - 16383.5) < 0.01);
    assert(std::fabs(kompi::halfMetersToAltitudeMeters(-32768) - (-16384.0)) < 0.01);

    // Wrong net_id rejected
    assert(!kompi::decodeAndValidatePacket(wire, sizeof(wire), 0x1234, rx));

    // Corrupted byte rejected via CRC-16
    wire[10] ^= 0x01;
    assert(!kompi::decodeAndValidatePacket(wire, sizeof(wire), 0x4B50, rx));

    // Wrong length rejected
    assert(!kompi::decodeAndValidatePacket(wire, sizeof(wire) - 1, 0x4B50, rx));

    std::printf("[PASS] testPacketCodecAndValidation\n");
}

void testMacToIdAndGc1109Curve() {
    const uint8_t mac1[6] = {0x24, 0x6F, 0x28, 0x11, 0x22, 0x33};
    const uint8_t mac2[6] = {0x24, 0x6F, 0x28, 0x11, 0x22, 0x34};
    char id1a[33], id1b[33], id2[33];
    kompi::macToDeviceIdHex(mac1, id1a);
    kompi::macToDeviceIdHex(mac1, id1b);
    kompi::macToDeviceIdHex(mac2, id2);

    assert(std::strlen(id1a) == 32);
    assert(std::strcmp(id1a, id1b) == 0);
    assert(std::strcmp(id1a, id2) != 0);
    for (int i = 0; i < 32; ++i) {
        char c = id1a[i];
        assert((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'));
    }

    char suf[5];
    kompi::macToShortSuffix(mac1, suf);
    assert(std::strcmp(suf, "2233") == 0);

    // Heltec V4 GC1109 curve verification:
    // p=22 -> floor(0.0004*10648 - 0.011*484 + 1.0866*22 - 11.365) = floor(11.4754) = 11
    // p=27 -> floor(0.0004*19683 - 0.011*729 + 1.0866*27 - 11.365) = floor(17.8274) = 17
    // p=28 -> floor(0.0004*21952 - 0.011*784 + 1.0866*28 - 11.365) = floor(19.2166) = 19
    assert(kompi::gc1109TargetDbmToSx1262Power(22) == 11);
    assert(kompi::gc1109TargetDbmToSx1262Power(27) == 17);
    assert(kompi::gc1109TargetDbmToSx1262Power(28) == 19);
    assert(kompi::gc1109TargetDbmToSx1262Power(0) == -9);
    assert(kompi::gc1109TargetDbmToSx1262Power(35) == 20);

    // Heltec V4.3 KCT8103L curve verification:
    assert(kompi::kct8103lTargetDbmToSx1262Power(22) == 9);
    assert(kompi::kct8103lTargetDbmToSx1262Power(27) == 16);
    assert(kompi::kct8103lTargetDbmToSx1262Power(28) == 21);
    assert(kompi::kct8103lTargetDbmToSx1262Power(0) == -9);
    assert(kompi::kct8103lTargetDbmToSx1262Power(35) == 22);

    // Heltec Wireless Tracker V2 KCT8103L curve verification:
    assert(kompi::kct8103lTrackerV2TargetDbmToSx1262Power(22) == 8);
    assert(kompi::kct8103lTrackerV2TargetDbmToSx1262Power(27) == 15);
    assert(kompi::kct8103lTrackerV2TargetDbmToSx1262Power(28) == 21);
    assert(kompi::kct8103lTrackerV2TargetDbmToSx1262Power(0) == -9);
    assert(kompi::kct8103lTrackerV2TargetDbmToSx1262Power(35) == 22);

    std::printf("[PASS] testMacToIdAndGc1109Curve\n");
}

void testSeenCacheAndFloodRelay() {
    kompi::SeenCache cache;
    const uint8_t macA[6] = {1, 2, 3, 4, 5, 6};
    assert(!cache.hasSeen(macA, 1, 1000));
    cache.record(macA, 1, 1000);
    assert(cache.hasSeen(macA, 1, 10000));
    assert(!cache.hasSeen(macA, 2, 10000));
    assert(!cache.hasSeen(macA, 1, 32000));  // expired after 30s

    // Multi-hop relay TTL decrement and stop at TTL=0
    const uint8_t relayMac[6] = {0x10, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t peerMac[6] = {0x20, 0x00, 0x00, 0x00, 0x00, 0x02};
    kompi::TrackerEngine relayNode;
    kompi::TrackerConfig cfg{};
    cfg.role = kompi::DeviceRole::SLAVE;
    relayNode.init(relayMac, cfg, 0);

    kompi::MeshPacket p{};
    p.magic_ver = kompi::PKT_MAGIC_TELEMETRY;
    p.setTtl(2);
    p.setFlags(false, true, false);
    p.seq = 7;
    std::memcpy(p.node_id, peerMac, 6);
    p.net_id = cfg.netId;

    auto act1 = relayNode.onRxBlePacket(p, -65, 1000);
    assert(act1.shouldRelay);
    assert(act1.relayPkt.ttl() == 1);

    // Duplicate dropped
    auto actDup = relayNode.onRxBlePacket(p, -65, 2000);
    assert(!actDup.shouldRelay);

    // TTL=0 is accepted but not relayed further
    p.seq = 8;
    p.setTtl(0);
    auto actZero = relayNode.onRxBlePacket(p, -65, 3000);
    assert(!actZero.shouldRelay);

    std::printf("[PASS] testSeenCacheAndFloodRelay\n");
}

void testSlaveAndMultiMasterFailoverAndJson() {
    const uint8_t m1Mac[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t m2Mac[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x02};
    const uint8_t s1Mac[6] = {0xBB, 0x00, 0x00, 0x00, 0x00, 0x01};

    kompi::TrackerConfig mCfg{};
    mCfg.role = kompi::DeviceRole::MASTER;
    kompi::TrackerConfig sCfg{};
    sCfg.role = kompi::DeviceRole::SLAVE;

    kompi::TrackerEngine master1, master2, slave1;
    master1.init(m1Mac, mCfg, 0);
    master2.init(m2Mac, mCfg, 0);
    slave1.init(s1Mac, sCfg, 0);

    kompi::GpsFix m1Fix{true, -27.470000, 153.020000, 1764240000000ULL, 9, true, 12.5};
    kompi::GpsFix m2Fix{true, -27.471000, 153.021000, 1764240000000ULL, 8, true, 15.0};
    kompi::GpsFix s1Fix{true, 43.123456, 0.123456, 1764240000000ULL, 7, true, 42.5};

    // t=0: Master1 emits beacon; Slave1 emits BLE; Master1 receives Slave1 via BLE.
    auto m1Tick0 = master1.tick(0, m1Fix, 90);
    assert(m1Tick0.sendBleSelf);
    assert(!m1Tick0.masterWantLoraRx);

    auto s1Tick0 = slave1.tick(0, s1Fix, 87);
    assert(s1Tick0.sendBleSelf);
    assert(!s1Tick0.slaveLoraFallbackActive);

    // Slave1 hears Master1 beacon at t=100ms
    slave1.onRxBlePacket(m1Tick0.bleSelfPkt, -55, 100);
    // Master1 hears Slave1 at t=200ms
    master1.onRxBlePacket(s1Tick0.bleSelfPkt, -58, 200);
    assert(master1.peerCounts().bleActive == 1);
    assert(!master1.tick(5000, m1Fix, 90).masterWantLoraRx);

    // t=21000ms (>20s with no BLE between Master1 and Slave1):
    // Slave1 goes out of BLE range -> activates LoRa TX fallback
    auto s1TickLost = slave1.tick(21000, s1Fix, 87, 0);
    assert(s1TickLost.slaveLoraFallbackActive);
    assert(s1TickLost.sendLoraSelf);
    assert(s1TickLost.loraSelfPkt.isViaLora());
    assert(s1TickLost.loraSelfPkt.isAltValid());

    // Master1 detects missing Slave1 (>20s since last BLE) -> enables LoRa RX
    auto m1TickLost = master1.tick(21000, m1Fix, 90);
    assert(m1TickLost.masterWantLoraRx);
    assert(master1.peerCounts().missingBle == 1);

    // Master1 receives Slave1 packet over LoRa -> marks ACTIVE_LORA & relays via BLE mesh to Master2
    auto loraRxAct = master1.onRxLoraPacket(s1TickLost.loraSelfPkt, -108, 6.5f, 21200);
    assert(loraRxAct.shouldRelay);
    assert(loraRxAct.relayPkt.isViaLora());
    assert(loraRxAct.relayPkt.isAltValid());
    assert(master1.peerCounts().loraActive == 1);

    // Master2 receives the BLE-relayed LoRa packet from Master1
    master2.onRxBlePacket(loraRxAct.relayPkt, -50, 21250);
    assert(master2.peerCounts().loraActive == 1);

    // Verify Master2 JSON array output matches json-format.json schema
    std::string jsonArr;
    master2.tick(25000, m2Fix, 95);
    master2.serializeFleetJson(jsonArr);
    assert(jsonArr.front() == '[' && jsonArr.back() == ']');
    assert(jsonArr.find("\"v\":1") != std::string::npos);
    assert(jsonArr.find(slave1.selfIdHex()) != std::string::npos);
    assert(jsonArr.find("\"lat\":43.123456") != std::string::npos);
    assert(jsonArr.find("\"lon\":0.123456") != std::string::npos);
    assert(jsonArr.find("\"alt\":42.5") != std::string::npos);
    assert(jsonArr.find("\"alt\":15.0") != std::string::npos);
    assert(jsonArr.find("\"battery\":87") != std::string::npos);
    assert(jsonArr.find("\"timestamp\":1764240000000") != std::string::npos);

    // Recovery: Slave1 walks back into BLE range and hears Master1 beacon at t=30000ms
    auto m1TickRec = master1.tick(30000, m1Fix, 90);
    slave1.onRxBlePacket(m1TickRec.bleSelfPkt, -52, 30100);
    auto s1TickRec = slave1.tick(30150, s1Fix, 87, 0);
    assert(!s1TickRec.slaveLoraFallbackActive);
    assert(!s1TickRec.sendLoraSelf);

    // Master1 hears Slave1 over BLE again -> Slave1 returns to ACTIVE_BLE -> LoRa RX turns OFF
    master1.onRxBlePacket(s1TickRec.bleSelfPkt, -54, 30200);
    auto m1TickRec2 = master1.tick(30300, m1Fix, 90);
    assert(!m1TickRec2.masterWantLoraRx);
    assert(master1.peerCounts().bleActive == 1);
    assert(master1.peerCounts().loraActive == 0);
    assert(master1.peerCounts().missingBle == 0);

    std::printf("[PASS] testSlaveAndMultiMasterFailoverAndJson\n");
}

void testBleChunkingAndReassembly20Nodes() {
    // Build a 20-node fleet JSON array (~2.6 KB)
    kompi::TrackerEngine master;
    kompi::TrackerConfig mCfg{};
    mCfg.role = kompi::DeviceRole::MASTER;
    const uint8_t mMac[6] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
    master.init(mMac, mCfg, 0);

    for (uint8_t i = 1; i <= 19; ++i) {
        kompi::MeshPacket p{};
        p.magic_ver = kompi::PKT_MAGIC_TELEMETRY;
        p.setTtl(3);
        p.setFlags(false, true, false);
        p.seq = 1;
        p.node_id[0] = 0xCC;
        p.node_id[5] = i;
        p.lat_e6 = -27470000 + i * 100;
        p.lon_e6 = 153020000 + i * 100;
        p.battery = static_cast<uint8_t>(50 + i);
        p.ts_sec = 1764240000U + i;
        p.net_id = mCfg.netId;
        master.onRxBlePacket(p, -60, 100 + i);
    }

    kompi::GpsFix fix{true, -27.470000, 153.020000, 1764240000000ULL, 10};
    master.tick(5000, fix, 88);

    std::string payload;
    master.serializeFleetJson(payload);
    assert(payload.size() > 2000);

    // Test both minimum MTU (23) and preferred MTU (517)
    const uint16_t mtus[2] = {23, 517};
    for (uint16_t mtu : mtus) {
        std::vector<std::vector<uint8_t>> chunks;
        assert(kompi::splitIntoChunks(7, payload, mtu, chunks));
        assert(chunks.size() > 1);

        kompi::ChunkReassembler reasm;
        std::string out;
        bool done = false;
        for (size_t i = 0; i < chunks.size(); ++i) {
            assert(chunks[i].size() <= static_cast<size_t>(mtu - 3));
            done = reasm.feed(chunks[i].data(), chunks[i].size(), out);
            if (i + 1 < chunks.size()) {
                assert(!done);
            }
        }
    assert(done);
    assert(out == payload);
    }

    std::printf("[PASS] testBleChunkingAndReassembly20Nodes\n");
}

void testForceLoraLoraOnlyAndControlBroadcast() {
    const uint8_t mMac[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x10};
    const uint8_t sMac[6] = {0xBB, 0x00, 0x00, 0x00, 0x00, 0x20};

    kompi::TrackerConfig mCfg{};
    mCfg.role = kompi::DeviceRole::MASTER;
    kompi::TrackerConfig sCfg{};
    sCfg.role = kompi::DeviceRole::SLAVE;

    kompi::TrackerEngine master, slave;
    master.init(mMac, mCfg, 0);
    slave.init(sMac, sCfg, 0);

    kompi::GpsFix sFix{true, -26.722148, 153.062460, 1764240000000ULL, 6};
    kompi::GpsFix mFix{true, -26.722000, 153.062000, 1764240000000ULL, 7};

    // Master broadcasts LORA_ONLY control packet over BLE mesh
    kompi::MeshPacket ctrl = master.buildControlPacket(
        kompi::CTRL_CMD_SET_LORA_MODE,
        static_cast<uint8_t>(kompi::LoraModeConfig::LORA_ONLY),
        KOMPI_MESH_MAX_TTL,
        1000);
    uint8_t wire[kompi::MESH_PACKET_SIZE];
    kompi::encodePacket(ctrl, wire);
    kompi::MeshPacket decodedCtrl{};
    assert(kompi::decodeAndValidatePacket(wire, sizeof(wire), mCfg.netId, decodedCtrl));

    auto sCtrlAct = slave.onRxBlePacket(decodedCtrl, -45, 1050);
    assert(sCtrlAct.controlApplied);
    assert(sCtrlAct.newLoraMode == kompi::LoraModeConfig::LORA_ONLY);
    assert(sCtrlAct.shouldRelay);

    // Slave in LORA_ONLY mutes BLE self TX and immediately enables LoRa TX every 5s
    auto sTick1 = slave.tick(1100, sFix, 88, 0);
    assert(sTick1.slaveLoraFallbackActive);
    assert(sTick1.sendLoraSelf);
    auto sTickBleWindow = slave.tick(5000, sFix, 88, 0);
    assert(!sTickBleWindow.sendBleSelf);
    auto sTickLora2 = slave.tick(6100, sFix, 88, 0);
    assert(sTickLora2.sendLoraSelf);

    // Master in LORA_ONLY ignores direct Slave BLE telemetry, accepts Slave LoRa packet
    auto mCfgOnly = master.config();
    mCfgOnly.loraMode = kompi::LoraModeConfig::LORA_ONLY;
    master.setConfig(mCfgOnly, 1000);
    assert(master.tick(1100, mFix, 90).masterWantLoraRx);

    kompi::MeshPacket fakeDirectBle{};
    fakeDirectBle.magic_ver = kompi::PKT_MAGIC_TELEMETRY;
    fakeDirectBle.setTtl(3);
    fakeDirectBle.setFlags(false, true, false);
    fakeDirectBle.seq = 99;
    std::memcpy(fakeDirectBle.node_id, sMac, 6);
    fakeDirectBle.net_id = mCfg.netId;
    master.onRxBlePacket(fakeDirectBle, -40, 1200);
    assert(master.peerCounts().bleActive == 0);

    auto loraAct = master.onRxLoraPacket(sTick1.loraSelfPkt, -58, 9.5f, 1300);
    assert(loraAct.shouldRelay);
    assert(master.peerCounts().loraActive == 1);

    // Verify Diagnostics JSON serialization
    kompi::DiagnosticsCounters dc{};
    dc.uptimeS = 42;
    dc.freeHeapKb = 260;
    dc.loraStateStr = "RX_ON";
    dc.loraTxOk = 3;
    dc.loraRxOk = 1;
    dc.loraLastRssi = -58;
    dc.loraLastSnr = 9.5f;
    std::string diagJson;
    master.serializeDiagnosticsJson(2300, dc, diagJson);
    assert(diagJson.find("\"lora_mode\":\"LORA_ONLY\"") != std::string::npos);
    assert(diagJson.find("\"tx_ok\":3") != std::string::npos);
    assert(diagJson.find("\"state\":\"LORA\"") != std::string::npos);
    assert(diagJson.find("\"lora_age_s\":1") != std::string::npos);

    // Master broadcasts AUTO -> Slave returns to AUTO
    kompi::MeshPacket ctrlAuto = master.buildControlPacket(
        kompi::CTRL_CMD_SET_LORA_MODE,
        static_cast<uint8_t>(kompi::LoraModeConfig::AUTO),
        KOMPI_MESH_MAX_TTL,
        7000);
    auto sAutoAct = slave.onRxBlePacket(ctrlAuto, -45, 7050);
    assert(sAutoAct.controlApplied);
    assert(sAutoAct.newLoraMode == kompi::LoraModeConfig::AUTO);

    std::printf("[PASS] testForceLoraLoraOnlyAndControlBroadcast\n");
}

void testOtaProtocolAndFwVersionJson() {
    // IEEE 802.3 CRC32 standard test vector ("123456789" -> 0xCBF43926)
    const char* vec = "123456789";
    uint32_t crc = kompi::otaCrc32Init();
    crc = kompi::otaCrc32Update(crc, reinterpret_cast<const uint8_t*>(vec), 9);
    crc = kompi::otaCrc32Final(crc);
    assert(crc == 0xCBF43926UL);

    // Chunk sizing across ATT MTUs
    assert(kompi::otaComputeChunkSize(23) == 16);
    assert(kompi::otaComputeChunkSize(185) == 176);
    assert(kompi::otaComputeChunkSize(247) == 240);
    assert(kompi::otaComputeChunkSize(517) == 480);

    // Data frame parser validation
    uint32_t off = 0;
    const uint8_t* payload = nullptr;
    size_t payloadLen = 0;
    const uint8_t shortBuf[4] = {1, 2, 3, 4};
    assert(!kompi::otaParseDataFrame(shortBuf, sizeof(shortBuf), off, payload, payloadLen));
    assert(!kompi::otaParseDataFrame(nullptr, 10, off, payload, payloadLen));

    uint8_t tooBig[4 + KOMPI_OTA_MAX_CHUNK_BYTES + 1] = {0};
    assert(!kompi::otaParseDataFrame(tooBig, sizeof(tooBig), off, payload, payloadLen));

    const uint8_t validBuf[7] = {0x40, 0x10, 0x02, 0x00, 0xAA, 0xBB, 0xCC};
    assert(kompi::otaParseDataFrame(validBuf, sizeof(validBuf), off, payload, payloadLen));
    assert(off == 0x00021040UL);
    assert(payloadLen == 3);
    assert(payload[0] == 0xAA && payload[1] == 0xBB && payload[2] == 0xCC);

    // JSON firmware version & MTU fields
    const uint8_t mMac[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    const uint8_t sMac[6] = {0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC};
    kompi::TrackerConfig cfg{};
    cfg.role = kompi::DeviceRole::MASTER;

    kompi::TrackerEngine eng;
    eng.init(mMac, cfg, 0);
    kompi::GpsFix mFix{true, -27.470100, 153.025100, 1764240000000ULL, 9};
    eng.tick(1000, mFix, 85);

    kompi::MeshPacket sPkt{};
    sPkt.magic_ver = kompi::PKT_MAGIC_TELEMETRY;
    sPkt.setTtl(3);
    sPkt.setFlags(false, true, false);
    sPkt.seq = 5;
    std::memcpy(sPkt.node_id, sMac, 6);
    sPkt.lat_e6 = -27470200;
    sPkt.lon_e6 = 153025200;
    sPkt.battery = 76;
    sPkt.ts_sec = 1764240001;
    sPkt.net_id = cfg.netId;
    eng.onRxBlePacket(sPkt, -50, 1200);

    std::string fleetJson;
    eng.serializeFleetJson(fleetJson);
    assert(fleetJson.find("\"fw\":\"" KOMPI_FW_VERSION "\"") != std::string::npos);
    assert(fleetJson.find("\"fw\":null") != std::string::npos);
    assert(fleetJson.find("\"alt\":null") != std::string::npos);

    kompi::DiagnosticsCounters dc{};
    dc.bleMtu = 517;
    dc.gps.valid = true;
    dc.gps.altValid = true;
    dc.gps.altM = 31.5;
    std::string devInfo;
    eng.serializeDeviceInfoJson(KOMPI_FW_VERSION, "KOMPI-M-5566", dc, devInfo);
    assert(devInfo.find("\"fw\":\"" KOMPI_FW_VERSION "\"") != std::string::npos);
    assert(devInfo.find("\"board\":\"" KOMPI_BOARD_ID "\"") != std::string::npos);
    assert(devInfo.find("\"alt\":31.5") != std::string::npos);
    assert(devInfo.find("\"mtu\":517") != std::string::npos);

    std::string diagJson;
    eng.serializeDiagnosticsJson(1500, dc, diagJson);
    assert(diagJson.find("\"fw\":\"" KOMPI_FW_VERSION "\"") != std::string::npos);
    assert(diagJson.find("\"alt\":31.5") != std::string::npos);
    assert(diagJson.find("\"alt\":null") != std::string::npos);

    std::printf("[PASS] testOtaProtocolAndFwVersionJson\n");
}

void testStatusLedPatternsAndHysteresis() {
    kompi::StatusLed led;

    // Unsampled VBAT (0 mV) must not trigger low-battery latch
    led.updateBattery(0, 0);
    assert(!led.isLowBattery());

    // Normal battery hysteresis: ON <= 20%, OFF >= 25%
    led.updateBattery(21, 3600);
    assert(!led.isLowBattery());
    led.updateBattery(20, 3550);
    assert(led.isLowBattery());
    led.updateBattery(24, 3620);
    assert(led.isLowBattery());
    led.updateBattery(25, 3680);
    assert(!led.isLowBattery());

    // BLE_ACTIVE: 120 ms blip in 3000 ms cycle
    assert(led.evaluate(0, kompi::LedLinkState::BLE_ACTIVE, false));
    assert(led.evaluate(119, kompi::LedLinkState::BLE_ACTIVE, false));
    assert(!led.evaluate(120, kompi::LedLinkState::BLE_ACTIVE, false));
    assert(!led.evaluate(1720, kompi::LedLinkState::BLE_ACTIVE, false));
    assert(led.evaluate(3050, kompi::LedLinkState::BLE_ACTIVE, false));

    // LORA_ACTIVE: 2 medium blinks (0..180, 330..510)
    assert(led.evaluate(0, kompi::LedLinkState::LORA_ACTIVE, false));
    assert(led.evaluate(179, kompi::LedLinkState::LORA_ACTIVE, false));
    assert(!led.evaluate(180, kompi::LedLinkState::LORA_ACTIVE, false));
    assert(!led.evaluate(329, kompi::LedLinkState::LORA_ACTIVE, false));
    assert(led.evaluate(330, kompi::LedLinkState::LORA_ACTIVE, false));
    assert(led.evaluate(509, kompi::LedLinkState::LORA_ACTIVE, false));
    assert(!led.evaluate(510, kompi::LedLinkState::LORA_ACTIVE, false));

    // NO_SIGNAL: 1000 ms long pulse (0..1000)
    assert(led.evaluate(0, kompi::LedLinkState::NO_SIGNAL, false));
    assert(led.evaluate(999, kompi::LedLinkState::NO_SIGNAL, false));
    assert(!led.evaluate(1000, kompi::LedLinkState::NO_SIGNAL, false));
    assert(!led.evaluate(1720, kompi::LedLinkState::NO_SIGNAL, false));

    // Low-battery overlay: triple-flicker at [1700..1750, 1820..1870, 1940..1990]
    led.updateBattery(18, 3500);
    assert(led.isLowBattery());
    for (kompi::LedLinkState st : {
             kompi::LedLinkState::BLE_ACTIVE,
             kompi::LedLinkState::LORA_ACTIVE,
             kompi::LedLinkState::NO_SIGNAL}) {
        assert(!led.evaluate(1699, st, false));
        assert(led.evaluate(1700, st, false));
        assert(led.evaluate(1749, st, false));
        assert(!led.evaluate(1750, st, false));
        assert(led.evaluate(1820, st, false));
        assert(!led.evaluate(1870, st, false));
        assert(led.evaluate(1940, st, false));
        assert(!led.evaluate(1990, st, false));
    }
    // Verify BLE blip still stays clean in first half while low-battery is active
    assert(led.evaluate(50, kompi::LedLinkState::BLE_ACTIVE, false));
    assert(!led.evaluate(250, kompi::LedLinkState::BLE_ACTIVE, false));

    // OTA mode overrides link/battery patterns (150 ms half-period)
    assert(led.evaluate(0, kompi::LedLinkState::NO_SIGNAL, true));
    assert(!led.evaluate(150, kompi::LedLinkState::NO_SIGNAL, true));
    assert(led.evaluate(300, kompi::LedLinkState::BLE_ACTIVE, true));
    assert(!led.evaluate(1720, kompi::LedLinkState::NO_SIGNAL, true));

    // Verify TrackerEngine::isSlaveBleLinked
    const uint8_t mMac[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t sMac[6] = {0xBB, 0x00, 0x00, 0x00, 0x00, 0x02};
    kompi::TrackerConfig sCfg{};
    sCfg.role = kompi::DeviceRole::SLAVE;
    kompi::TrackerEngine slave;
    slave.init(sMac, sCfg, 0);
    assert(!slave.isSlaveBleLinked(1000));

    kompi::MeshPacket mPkt{};
    mPkt.magic_ver = kompi::PKT_MAGIC_MASTER_BEACON;
    mPkt.setTtl(4);
    mPkt.setFlags(true, true, false);
    mPkt.seq = 1;
    std::memcpy(mPkt.node_id, mMac, 6);
    mPkt.net_id = sCfg.netId;
    slave.onRxBlePacket(mPkt, -45, 5000);
    assert(slave.isSlaveBleLinked(5000));
    assert(slave.isSlaveBleLinked(5000 + KOMPI_SLAVE_BLE_LOST_MS));
    assert(!slave.isSlaveBleLinked(5000 + KOMPI_SLAVE_BLE_LOST_MS + 1));

    std::printf("[PASS] testStatusLedPatternsAndHysteresis\n");
}

void testNodeInfoFwPropagation() {
    // 1. Pack / unpack / decode wire roundtrip
    uint32_t packed = kompi::packFirmwareVersion(0, 1, 2, 43);
    uint8_t maj = 0, min = 0, pat = 0, hw = 0;
    kompi::unpackFirmwareVersion(packed, maj, min, pat, hw);
    assert(maj == 0 && min == 1 && pat == 2 && hw == 43);
    char fwStr[16];
    kompi::formatFirmwareVersion(maj, min, pat, fwStr);
    assert(std::string(fwStr) == "0.1.2");

    // 2. Full Master <-> Slave BLE + LoRa node-info propagation
    const uint8_t mMac[6] = {0xAA, 0x11, 0x22, 0x33, 0x44, 0x55};
    const uint8_t sMac[6] = {0xBB, 0x11, 0x22, 0x33, 0x44, 0x66};
    kompi::TrackerConfig mCfg{}, sCfg{};
    mCfg.role = kompi::DeviceRole::MASTER;
    sCfg.role = kompi::DeviceRole::SLAVE;

    kompi::TrackerEngine master, slave;
    master.init(mMac, mCfg, 0);
    slave.init(sMac, sCfg, 0);

    kompi::GpsFix mFix{true, -26.722000, 153.062000, 1764240000000ULL, 9};
    kompi::GpsFix sFix{true, -26.722500, 153.062500, 1764240000000ULL, 8};

    // Slave sends telemetry at t=100ms, then node_info at t=1500ms
    auto sTel = slave.tick(100, sFix, 91, 0);
    assert(sTel.sendBleSelf);
    master.onRxBlePacket(sTel.bleSelfPkt, -42, 120);

    auto sInfo = slave.tick(1500, sFix, 91, 0);
    assert(sInfo.sendBleNodeInfo);

    uint8_t wire[kompi::MESH_PACKET_SIZE];
    kompi::encodePacket(sInfo.bleNodeInfoPkt, wire);
    kompi::MeshPacket decoded{};
    assert(kompi::decodeAndValidatePacket(wire, sizeof(wire), mCfg.netId, decoded));
    assert(decoded.magic_ver == kompi::PKT_MAGIC_NODE_INFO);

    auto mInfoAct = master.onRxBlePacket(decoded, -44, 1550);
    assert(mInfoAct.shouldRelay);
    assert(mInfoAct.relayPkt.ttl() == KOMPI_MESH_MAX_TTL - 1);

    master.tick(5100, mFix, 93, 0);
    std::string fleetJson;
    master.serializeFleetJson(fleetJson);
    assert(fleetJson.find("\"fw\":\"null\"") == std::string::npos);
    assert(fleetJson.find("\"fw\":null") == std::string::npos);
    assert(fleetJson.find("-26.722500") != std::string::npos);

    // Ensure both Master and Slave carry "fw":"0.1.2"
    size_t firstFw = fleetJson.find("\"fw\":\"" KOMPI_FW_VERSION "\"");
    assert(firstFw != std::string::npos);
    size_t secondFw = fleetJson.find("\"fw\":\"" KOMPI_FW_VERSION "\"", firstFw + 1);
    assert(secondFw != std::string::npos);

    // Diagnostics JSON also reports peer fw
    kompi::DiagnosticsCounters dc{};
    std::string diagJson;
    master.serializeDiagnosticsJson(5200, dc, diagJson);
    assert(diagJson.find("\"id_short\":\"4466\",\"fw\":\"" KOMPI_FW_VERSION "\"") != std::string::npos);

    // LoRa NODE_INFO path also works & relays to BLE with via_lora=1
    kompi::MeshPacket loraInfo = decoded;
    loraInfo.seq = 200;
    loraInfo.setTtl(0);
    auto mLoraAct = master.onRxLoraPacket(loraInfo, -65, 9.0f, 6000);
    assert(mLoraAct.shouldRelay);
    assert(mLoraAct.relayPkt.isViaLora());
    assert(mLoraAct.relayPkt.ttl() == KOMPI_MESH_RELAY_TTL_LORA);

    std::printf("[PASS] testNodeInfoFwPropagation\n");
}

void testLoraRegionConfigAndBroadcast() {
    kompi::LoraRegion reg = kompi::LoraRegion::AU915;
    assert(kompi::TrackerEngine::parseLoraRegionString("au915", reg) && reg == kompi::LoraRegion::AU915);
    assert(kompi::TrackerEngine::parseLoraRegionString("EU868", reg) && reg == kompi::LoraRegion::EU868);
    assert(kompi::TrackerEngine::parseLoraRegionString("Us915", reg) && reg == kompi::LoraRegion::US915);
    assert(!kompi::TrackerEngine::parseLoraRegionString("CN470", reg));
    assert(!kompi::TrackerEngine::parseLoraRegionString("", reg));

    assert(kompi::TrackerEngine::defaultFreqForRegion(kompi::LoraRegion::AU915) == 916800000UL);
    assert(kompi::TrackerEngine::defaultFreqForRegion(kompi::LoraRegion::EU868) == 869525000UL);
    assert(kompi::TrackerEngine::defaultFreqForRegion(kompi::LoraRegion::US915) == 906875000UL);

    assert(kompi::TrackerEngine::isFreqValidForRegion(kompi::LoraRegion::AU915, 915000000UL));
    assert(!kompi::TrackerEngine::isFreqValidForRegion(kompi::LoraRegion::AU915, 910000000UL));
    assert(kompi::TrackerEngine::isFreqValidForRegion(kompi::LoraRegion::EU868, 869525000UL));
    assert(!kompi::TrackerEngine::isFreqValidForRegion(kompi::LoraRegion::EU868, 916800000UL));
    assert(kompi::TrackerEngine::isFreqValidForRegion(kompi::LoraRegion::US915, 902000000UL));
    assert(!kompi::TrackerEngine::isFreqValidForRegion(kompi::LoraRegion::US915, 869525000UL));

    // Sub-band regulatory TX limits
    assert(kompi::TrackerEngine::maxTxPowerForRegion(kompi::LoraRegion::AU915, 916800000UL) == 27);
    assert(kompi::TrackerEngine::maxTxPowerForRegion(kompi::LoraRegion::US915, 906875000UL) == 27);
    assert(kompi::TrackerEngine::maxTxPowerForRegion(kompi::LoraRegion::EU868, 869525000UL) == 27);
    assert(kompi::TrackerEngine::maxTxPowerForRegion(kompi::LoraRegion::EU868, 868100000UL) == 14);

    // Sanitization: invalid frequency resets to region default, TX power clamps cleanly
    kompi::TrackerConfig cfg{};
    cfg.loraRegion = kompi::LoraRegion::EU868;
    cfg.loraFreqHz = 916800000UL;
    cfg.loraTxPowerDbm = 22;
    kompi::TrackerEngine::sanitizeLoraConfig(cfg);
    assert(cfg.loraFreqHz == 869525000UL);
    assert(cfg.loraTxPowerDbm == 22);

    cfg.loraFreqHz = 868100000UL;
    cfg.loraTxPowerDbm = 22;
    kompi::TrackerEngine::sanitizeLoraConfig(cfg);
    assert(cfg.loraFreqHz == 868100000UL);
    assert(cfg.loraTxPowerDbm == 14);

    // Fleet region broadcast over BLE Mesh -> Slave updates region + default freq and relays
    const uint8_t mMac[6] = {0xAA, 0x01, 0x02, 0x03, 0x04, 0x05};
    const uint8_t sMac[6] = {0xBB, 0x01, 0x02, 0x03, 0x04, 0x06};
    kompi::TrackerConfig mCfg{}, sCfg{};
    mCfg.role = kompi::DeviceRole::MASTER;
    sCfg.role = kompi::DeviceRole::SLAVE;

    kompi::TrackerEngine master, slave;
    master.init(mMac, mCfg, 0);
    slave.init(sMac, sCfg, 0);

    kompi::MeshPacket ctrl = master.buildControlPacket(
        kompi::CTRL_CMD_SET_LORA_REGION,
        static_cast<uint8_t>(kompi::LoraRegion::EU868),
        KOMPI_MESH_MAX_TTL,
        1000);
    uint8_t wire[kompi::MESH_PACKET_SIZE];
    kompi::encodePacket(ctrl, wire);
    kompi::MeshPacket decoded{};
    assert(kompi::decodeAndValidatePacket(wire, sizeof(wire), mCfg.netId, decoded));

    auto act = slave.onRxBlePacket(decoded, -48, 1100);
    assert(act.regionApplied);
    assert(act.newLoraRegion == kompi::LoraRegion::EU868);
    assert(act.shouldRelay);
    assert(slave.config().loraRegion == kompi::LoraRegion::EU868);
    assert(slave.config().loraFreqHz == 869525000UL);

    kompi::DiagnosticsCounters dc{};
    std::string devInfo, diagJson;
    slave.serializeDeviceInfoJson(KOMPI_FW_VERSION, "KOMPI-S-0406", dc, devInfo);
    assert(devInfo.find("\"lora_region\":\"EU868\"") != std::string::npos);
    assert(devInfo.find("\"lora_freq_hz\":869525000") != std::string::npos);

    slave.serializeDiagnosticsJson(1200, dc, diagJson);
    assert(diagJson.find("\"lora_region\":\"EU868\"") != std::string::npos);
    assert(diagJson.find("\"lora_freq_hz\":869525000") != std::string::npos);

    std::printf("[PASS] testLoraRegionConfigAndBroadcast\n");
}

void testPowerOffControlBroadcast() {
    const uint8_t mMac[6] = {0xAA, 0x10, 0x20, 0x30, 0x40, 0x50};
    const uint8_t sMac[6] = {0xBB, 0x10, 0x20, 0x30, 0x40, 0x60};
    kompi::TrackerConfig mCfg{}, sCfg{};
    mCfg.role = kompi::DeviceRole::MASTER;
    sCfg.role = kompi::DeviceRole::SLAVE;

    kompi::TrackerEngine master, slave;
    master.init(mMac, mCfg, 0);
    slave.init(sMac, sCfg, 0);

    kompi::MeshPacket ctrl = master.buildControlPacket(
        kompi::CTRL_CMD_POWER_OFF,
        0,
        KOMPI_MESH_MAX_TTL,
        1000);
    uint8_t wire[kompi::MESH_PACKET_SIZE];
    kompi::encodePacket(ctrl, wire);
    kompi::MeshPacket decoded{};
    assert(kompi::decodeAndValidatePacket(wire, sizeof(wire), mCfg.netId, decoded));

    auto act = slave.onRxBlePacket(decoded, -45, 1050);
    assert(act.powerOffApplied);
    assert(act.shouldRelay);
    assert(act.relayPkt.ttl() == KOMPI_MESH_MAX_TTL - 1);

    // Duplicate BLE packet ignored
    auto dup = slave.onRxBlePacket(decoded, -45, 1100);
    assert(!dup.powerOffApplied);
    assert(!dup.shouldRelay);

    // LoRa delivery path also applies power_off and preserves TTL decrement
    kompi::MeshPacket loraCtrl = decoded;
    loraCtrl.seq = 77;
    loraCtrl.setTtl(2);
    auto loraAct = slave.onRxLoraPacket(loraCtrl, -95, 5.0f, 1200);
    assert(loraAct.powerOffApplied);
    assert(loraAct.shouldRelay);
    assert(loraAct.relayPkt.ttl() == 1);

    std::printf("[PASS] testPowerOffControlBroadcast\n");
}

}  // namespace

int main() {
    testPacketCodecAndValidation();
    testMacToIdAndGc1109Curve();
    testSeenCacheAndFloodRelay();
    testSlaveAndMultiMasterFailoverAndJson();
    testBleChunkingAndReassembly20Nodes();
    testForceLoraLoraOnlyAndControlBroadcast();
    testOtaProtocolAndFwVersionJson();
    testStatusLedPatternsAndHysteresis();
    testNodeInfoFwPropagation();
    testLoraRegionConfigAndBroadcast();
    testPowerOffControlBroadcast();
    std::printf("ALL KOMPI CORE TESTS PASSED!\n");
    return 0;
}
