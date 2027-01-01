# Kompi Firmware Plan — Heltec Wireless Tracker V2 (BLE Mesh + LoRa Fallback GPS Tracker)

> **Note:** Originally drafted for Heltec WiFi LoRa 32 V4 (`v0.1.x`). Starting in **`v0.2.0`**, Kompi permanently targets the **Heltec Wireless Tracker V2** (see [`README.md`](../README.md) for current V2 hardware pins and [`BLE_APP_PROTOCOL.md`](BLE_APP_PROTOCOL.md) for the live GATT spec).

## 1. System Architecture Overview

Because the **ESP32-S3R2** supports **BLE 5.0 only** (no Classic Bluetooth / SPP), both the inter-device mesh and the phone app connection run concurrently on the **NimBLE** stack (`NimBLE-Arduino`).

```mermaid
flowchart LR
    subgraph Slaves ["Slave Nodes (BLE Mesh + LoRa Fallback)"]
        S1["Slave A (In BLE Range)<br/>GPS -> BLE Flood Mesh"]
        S2["Slave B (Out of BLE Range)<br/>GPS -> LoRa TX (AU915)"]
    end

    subgraph Masters ["Master Nodes (1 or More)"]
        M1["Master 1<br/>BLE Mesh + LoRa RX (on demand)<br/>+ BLE GATT Server"]
        M2["Master 2<br/>BLE Mesh + LoRa RX (on demand)<br/>+ BLE GATT Server"]
    end

    P1["Phone App 1"]
    P2["Phone App 2"]

    S1 <-->|"BLE Flood Mesh (multi-hop)"| M1
    S1 <-->|"BLE Flood Mesh (multi-hop)"| M2
    M1 <-->|"BLE Flood Mesh<br/>(syncs LoRa recoveries)"| M2
    S2 -.->|"LoRa 915 MHz<br/>(only when BLE lost)"| M1
    M1 <-->|"BLE GATT<br/>(Chunked JSON Array + Config)"| P1
    M2 <-->|"BLE GATT<br/>(Chunked JSON Array + Config)"| P2
```

### Concurrent BLE Mesh + Phone App Link (Time-Sliced Legacy ADV + Continuous Passive Scan + GATT)
1. **Connectable Legacy Advertising (Phone Link):**
   - Normally advertises connectable Legacy ADV (`KOMPI-M-XXXX` for Master, `KOMPI-S-XXXX` for Slave) exposing the Kompi GATT Service (`7a1f0001-4b4f-4d50-4900-000000000001`).
   - Any node (Master or Slave) can be connected to by the phone app to change its role (`MASTER` / `SLAVE`) or settings over BLE.
2. **Non-Connectable Burst Advertising (BLE Mesh TX):**
   - For each queued mesh broadcast or relay, the radio briefly switches advertising to non-connectable (`BLE_GAP_CONN_MODE_NON`) with the 26-byte binary `MeshPacket` in Manufacturer Specific Data (`Company ID 0x4B50`) for ~110 ms, then restores connectable Phone ADV (when no phone is connected).
   - Mesh TX bursts continue operating even while a phone is actively connected to the GATT Server.
3. **Continuous Passive Observer (BLE Mesh RX):**
   - Runs continuously on all nodes (`interval=100 ms`, `window=50 ms`, `activeScan=false`, `wantDuplicates=true`, `setMaxResults(0)` to avoid heap growth).

---

## 2. Wire Protocol & JSON Mapping

### Unified 27-Byte Binary Packet (`MeshPacket`)
Used identically over both BLE Mesh Manufacturer Data (fits exact 31-byte Legacy ADV limit: `2B header + 2B Company ID 0x4B50 + 27B packet`) and AU915 LoRa frames:

| Offset | Field | Size | Type | Description |
|---|---|---|---|---|
| 0 | `magic_ver` | 1 B | `uint8_t` | `0x11` = Telemetry, `0x12` = Master Beacon, `0x13` = Control, `0x14` = Node Info |
| 1 | `ttl_flags` | 1 B | `uint8_t` | `[3:0]` TTL (`0..4`); Bit 4: `is_master`; Bit 5: `gps_valid`; Bit 6: `via_lora`; Bit 7: `alt_valid` |
| 2 | `seq` | 1 B | `uint8_t` | Rolling sequence number (`0..255`) |
| 3 | `node_id` | 6 B | `uint8_t[6]` | ESP32 eFuse MAC address |
| 9 | `pos_bat` *(or `arg0`/`arg1`)* | 8 B | `uint64_t` LE | Telemetry/Beacon: bits `[0..27]` `lat_e6` (signed `lat × 10⁶`), bits `[28..56]` `lon_e6` (signed `lon × 10⁶`), bits `[57..63]` `battery` (`0..100`). For `0x13`/`0x14`: two raw 32-bit words (`[9..12]`, `[13..16]`). |
| 17 | `alt_half_m` *(or `battery`+`rsv`)* | 2 B | `int16_t` LE | Telemetry/Beacon: signed GPS altitude in `0.5 m` units MSL (`-16384.0 .. +16383.5 m`). For `0x13`/`0x14`: byte 17 `battery`, byte 18 `0`. |
| 19 | `ts_sec` | 4 B | `uint32_t` | UTC Unix epoch in seconds (`0` if unsynced) |
| 23 | `net_id` | 2 B | `uint16_t` | Fleet/network group ID (default `0x4B50`) |
| 25 | `crc16` | 2 B | `uint16_t` | CRC-16/CCITT-FALSE over bytes `0..24` |
| **Total** | | **27 B** | | |

### Mapping to `json-format.json`
Masters serialize a JSON array of all tracked devices (including the Master itself and other Masters) to the connected phone:
```json
[
  {
    "v": 1,
    "fw": "0.2.1",
    "id": "D41D8CD98F00B204E9800998ECF8427E",
    "lat": 43.123456,
    "lon": 0.123456,
    "alt": 42.5,
    "battery": 87,
    "timestamp": 1764240000000
  }
]
```
- `id`: 32 uppercase hex characters derived deterministically from `SHA-256(mac[0..5])` truncated to 16 bytes.
- `timestamp`: `ts_sec * 1000ULL` (milliseconds since Unix epoch), backed by NEO-6M UTC synced to ESP32 RTC (or phone-seeded epoch before GPS lock).

---

## 3. Failover State Machines (BLE Mesh <-> LoRa)

### Multi-Hop BLE Flood Routing (All Nodes)
- 64-entry seen cache `(node_id, seq, rx_ms)` expires entries after 30 s.
- Valid packets with matching `net_id` (not already seen and not from self) are cached; if `TTL > 0`, `TTL` is decremented and the packet is re-queued for BLE broadcast with 15–60 ms random jitter.

### Slave Out-of-Range -> LoRa TX
- Every Master emits a Master Beacon (`magic_ver=0x12, is_master=1, TTL=4`) every 5 s.
- If a Slave receives no Master beacon over BLE for **20 s** (after initial boot grace / last heard Master), it enters `LORA_FALLBACK`:
  - BLE mesh scanning/advertising remains active for automatic recovery.
  - Every **8 s (±1.5 s jitter)**, powers ON GC1109 FEM + SX1262, sends a 26-byte LoRa packet (`via_lora=1`), and immediately puts SX1262 to sleep + powers OFF FEM.
- Upon receiving any Master beacon over BLE, the Slave immediately returns to `BLE_ONLY` and stops LoRa TX.

### Master Missing-Slave Detection -> LoRa RX + Multi-Master Relay
- Tracks `last_ble_rx_ms` and `last_lora_rx_ms` per peer.
- If any non-self Slave has `now - last_ble_rx_ms > 20 s` (and is not yet `STALE_OFFLINE` after 10 min), it is marked `MISSING_BLE`.
- While **≥ 1 Slave** is `MISSING_BLE` or `ACTIVE_LORA` (or `lora_mode == FORCE_ON`), the Master powers ON GC1109 FEM + SX1262 in continuous LoRa RX mode.
- Any LoRa packet received by a Master updates its fleet table (`ACTIVE_LORA`) **and** is relayed onto the BLE mesh (`via_lora=1, TTL=3`) so all other Masters receive the update too.
- When all Slaves return to `ACTIVE_BLE` (or age out to `STALE_OFFLINE` after 10 min), the Master puts SX1262 to sleep and powers OFF the FEM.

---

## 4. Heltec WiFi LoRa 32 V4 (V4.2) Hardware Pinout & Configuration

| Subsystem | Pins / Settings | Notes |
|---|---|---|
| MCU | ESP32-S3R2 (16MB Flash, 2MB QSPI PSRAM) | PlatformIO `memory_type = qio_qspi`, native USB-CDC (`GPIO19/20`) |
| SX1262 SPI | `NSS=8, SCK=9, MOSI=10, MISO=11, RST=12, BUSY=13, DIO1=14` | `DIO2` RF switch (`PA_CTX`), `DIO3` 1.8V TCXO |
| GC1109 FEM | `VFEM_Ctrl=GPIO7`, `PA_CSD=GPIO2`, `PA_CPS=GPIO46` | 17 dB Pi-attenuator compensated SX1262 power curve; powered OFF in sleep |
| Multi-Region RF | Default `AU915` (`916.8 MHz`), runtime `EU868` (`869.525 MHz`) / `US915` (`906.875 MHz`), `BW 125 kHz`, `SF9`, `CR 4/5`, `Sync 0x34` | Default `22 dBm` (configurable up to `27 dBm`, `14 dBm` outside EU868 869.4–869.65 MHz) |
| NEO-6M GPS | `UART1: RX=GPIO39, TX=GPIO38`, `9600 8N1`, `VGNSS_Ctrl=GPIO34` (LOW=ON) | NMEA parsed via `TinyGPSPlus`, UTC synced to ESP32 RTC |
| Battery ADC | `ADC_Ctrl=GPIO37` (HIGH=ON), `VBAT_Read=GPIO1` (`ADC1_CH0`) | `390k/100k` divider (`vbat_mv = adc_mv * 4.9f`) |
| OLED & I/O | `SDA=17, SCL=18, RST=21`, `Vext_Ctrl=GPIO36` (LOW=ON), `USER_SW=GPIO0`, `LED=GPIO35` | Short press `GPIO0` toggles OLED; 3s hold toggles Master/Slave |

---

## 5. Repository Layout

```text
kompi-firmware/
├── platformio.ini
├── docs/
│   ├── FIRMWARE_PLAN.md
│   └── BLE_APP_PROTOCOL.md
├── include/
│   ├── board_pins.h
│   ├── config.h
│   └── protocol.h
├── src/
│   ├── protocol.cpp
│   ├── ble_chunker.h / .cpp
│   ├── tracker_engine.h / .cpp
│   ├── storage.h / .cpp
│   ├── power_battery.h / .cpp
│   ├── gps_manager.h / .cpp
│   ├── lora_manager.h / .cpp
│   ├── ble_mesh.h / .cpp
│   ├── ble_gatt_phone.h / .cpp
│   ├── display_ui.h / .cpp
│   └── main.cpp
└── test/
    └── test_kompi_core.cpp
```
