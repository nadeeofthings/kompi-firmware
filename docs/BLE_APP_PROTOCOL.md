# Kompi Phone App BLE Communication Specification

**Protocol Version:** `1` (`v: 1`)  
**Target Hardware:** Heltec Wireless Tracker V2 (`ESP32-S3FN8` — BLE 5.0 only; Classic Bluetooth / SPP is not supported by ESP32-S3 silicon)

---

## 1. BLE Discovery & Advertising

Every Kompi node (both **Master** and **Slave**) advertises the Kompi GATT Service so the phone app can discover nodes, inspect basic status before connecting, connect to any **Master** to receive live fleet GPS JSON updates, or connect to **any node** to change its role (`MASTER` / `SLAVE`) or RF settings.

### Device Local Name
- **Master:** `KOMPI-M-XXXX` (where `XXXX` is the last 2 bytes of the node's BLE MAC in uppercase hex, e.g. `KOMPI-M-A412`)
- **Slave:** `KOMPI-S-XXXX` (e.g. `KOMPI-S-7C09`)

### Scan Filter
- **Primary Service UUID:** `7a1f0001-4b4f-4d50-4900-000000000001`
  *(Note: ASCII `"KOMP"` = `4B 4F 4D 50`, `"I"` = `49`)*

### Scan Response Manufacturer Metadata (Optional Pre-Connect Preview)
During connectable advertising windows, the scan response includes Manufacturer Specific Data under **Company ID `0x4B50`** (little-endian bytes `0x50, 0x4B` on the wire) with a 5-byte info payload (`magic = 0x01` distinguishes it from 27-byte mesh frames whose first byte is `0x11`..`0x14`):

| Byte | Field | Description |
|---|---|---|
| `0` | `ad_type` | `0x01` = Node Discovery Info |
| `1` | `role` | `0` = `SLAVE`, `1` = `MASTER` |
| `2` | `battery` | `0..100` (%) |
| `3` | `peer_count` | Number of active nodes currently tracked by this node |
| `4` | `flags` | Bit 0: `gps_fix_valid`; Bit 1: `lora_active`; Bit 2: `phone_connected` |

---

## 2. GATT Service & Characteristics

**Service UUID:** `7a1f0001-4b4f-4d50-4900-000000000001`

| Characteristic | UUID | Properties | Purpose |
|---|---|---|---|
| **Telemetry Stream** | `7a1f0002-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Chunked UTF-8 JSON array of all tracked devices (matching `json-format.json`). |
| **Config & Command** | `7a1f0003-4b4f-4d50-4900-000000000001` | `READ`, `WRITE`, `NOTIFY` | Read current config, write JSON command/config updates (e.g. role switch, fleet LoRa test), receive ACK/error notification. |
| **Device Info & Status** | `7a1f0004-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Single-packet JSON snapshot of this node's own ID, role, GPS fix, battery, LoRa counters, and peer link counts. |
| **Diagnostics Stream** | `7a1f0005-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Chunked (`[msg_id, chunk_idx, total_chunks]`) under-the-hood radio counters + per-peer BLE/LoRa link health table. |
| **OTA Control** | `7a1f0006-4b4f-4d50-4900-000000000001` | `READ`, `WRITE`, `NOTIFY` | JSON OTA session commands (`start`, `commit`, `abort`) and progress/resend/error ACKs. |
| **OTA Data** | `7a1f0007-4b4f-4d50-4900-000000000001` | `WRITE`, `WRITE_NR` | Binary firmware chunk frames (`[offset_le32 (4B)] + payload`). |

---

## 3. Connection & MTU Setup

1. Connect to the target node (`KOMPI-M-XXXX` for normal map tracking, or any node to configure its role).
2. **Negotiate MTU:** Request `MTU = 517` (Android `gatt.requestMtu(517)`; iOS negotiates automatically up to ~185–512 bytes).
   - Firmware supports any negotiated ATT MTU from `23` (20-byte ATT payload) up to `517` (512-byte ATT payload).
3. Enable notifications (write CCCD `0x2902` = `0x0001`) on:
   - **Telemetry Stream** (`7a1f0002-...`) — receives periodic fleet JSON snapshots every `report_interval_ms` (default 5000 ms) when connected to a Master.
   - **Config & Command** (`7a1f0003-...`) — receives JSON ACK/status after config writes.
   - **Device Info & Status** (`7a1f0004-...`) — optional, notifies when role/LoRa/status changes.
4. *(Recommended)* Write `{"epoch_ms": <phone_unix_ms>}` to **Config & Command** immediately after connecting if you want timestamps populated before the Master gets a cold-start GPS lock.

---

## 4. Telemetry Stream Framing & Reassembly (`7a1f0002-...`)

A fleet of 5–20 trackers produces roughly **650–2,600 bytes** of JSON, which can exceed a single BLE GATT notification. Every `NOTIFY` (and `READ`) on the Telemetry characteristic uses a **3-byte binary frame header** followed by a UTF-8 JSON slice:

```text
Byte 0        Byte 1          Byte 2            Bytes 3..(N-1)
+-----------+---------------+-----------------+-------------------------------+
| msg_id    | chunk_idx     | total_chunks    | UTF-8 JSON payload slice      |
| (uint8)   | (0..total-1)  | (1..255)        | (up to ATT_MTU - 6 bytes)     |
+-----------+---------------+-----------------+-------------------------------+
```

- **`msg_id`** (`0..255`): Increments by 1 for each new JSON snapshot message (wraps `255 -> 0`).
- **`chunk_idx`** (`0 .. total_chunks - 1`): Zero-based index of this chunk.
- **`total_chunks`** (`1 .. 255`): Total number of chunks in this `msg_id`.
- **Reassembly rules:**
  1. When a packet arrives with a new `msg_id` (or `chunk_idx == 0`), clear any incomplete buffer for previous `msg_id`s.
  2. Store the slice at `chunk_idx` for `msg_id`.
  3. Once all indices `0 .. total_chunks - 1` for `msg_id` have been received, concatenate them in index order and parse the resulting UTF-8 string as a JSON array.
  4. **Minimum payload:** If `chunk_idx == 0 && total_chunks == 1` and the payload is `[]`, there are currently 0 entries (note: a Master always includes itself once initialized, so an active Master sends at least 1 item).
  5. **GATT `READ` fallback:** Reading `7a1f0002-...` directly returns chunk `0` (useful only for single-chunk payloads; apps should always use `NOTIFY` for full multi-chunk delivery).

### Reassembled JSON Array Schema

Matches `/json-format.json` wrapped in a JSON array `[ ... ]`:

```json
[
  {
    "v": 1,
    "fw": "0.2.2",
    "id": "D41D8CD98F00B204E9800998ECF8427E",
    "lat": 43.123456,
    "lon": 0.123456,
    "alt": 42.5,
    "battery": 87,
    "timestamp": 1764240000000
  },
  {
    "v": 1,
    "fw": null,
    "id": "8A3F1C09E12B44D79011223344556677",
    "lat": -27.469771,
    "lon": 153.025124,
    "alt": null,
    "battery": 74,
    "timestamp": 1764240004000
  }
]
```

| Field | Type | Description |
|---|---|---|
| `v` | integer | Schema version (`1`). |
| `fw` | string \| null | Firmware semver string (e.g. `"0.2.3"`). Populated for the connected Master and for `v0.1.2`+ peers once their `PKT_MAGIC_NODE_INFO` (`0x14`) mesh frame arrives; `null` for pre-`0.1.2` peers or before first info frame. |
| `id` | string | 32 uppercase hex characters (`SHA-256(esp32_mac)[0..15]`). Stable per physical device across reboots and Master/Slave role changes. |
| `lat` | number | Latitude in decimal degrees (6 decimal places). `0.000000` if node has never acquired a GPS fix yet. |
| `lon` | number | Longitude in decimal degrees (6 decimal places). `0.000000` if node has never acquired a GPS fix yet. |
| `alt` | number \| null | GPS altitude above mean sea level in meters (`0.5 m` mesh resolution, serialized to 1 decimal place). `null` when no 3D GPS altitude fix is available yet. |
| `battery` | integer | Estimated LiPo battery percentage (`0..100`). |
| `timestamp` | integer | UTC Unix timestamp in **milliseconds** (`ts_sec * 1000`). `0` if neither GPS UTC nor phone epoch has been synced yet. |

> **Note:** Both the Master node itself (and any other Masters in the mesh) and all discovered Slave nodes are included in the array so the person in charge sees their own Master marker and any other Master operators on the map alongside all tracked Slaves.

---

## 5. Config & Command Characteristic (`7a1f0003-...`)

Plain UTF-8 JSON (not chunked; must fit in `< 400` bytes).

### `READ` Response (Current Persistent Settings)
```json
{
  "fw": "0.2.2",
  "role": "MASTER",
  "net_id": "4B50",
  "report_interval_ms": 5000,
  "lora_region": "AU915",
  "lora_mode": "AUTO",
  "lora_tx_power_dbm": 22,
  "lora_freq_hz": 916800000
}
```

### `WRITE` Request (All Fields Optional — Partial Updates Supported)
```json
{
  "role": "MASTER",
  "net_id": "4B50",
  "report_interval_ms": 5000,
  "lora_region": "EU868",
  "lora_mode": "AUTO",
  "lora_tx_power_dbm": 22,
  "lora_freq_hz": 869525000,
  "epoch_ms": 1764240000000,
  "request_snapshot": true,
  "reboot": false
}
```

| Key | Accepted Values | Behavior |
|---|---|---|
| `role` | `"MASTER"` or `"SLAVE"` (case-insensitive) | Saves to NVS and immediately switches node role at runtime, updates BLE advertised name (`KOMPI-M-XXXX` / `KOMPI-S-XXXX`), and notifies `Device Info` + `Config` ACK. |
| `net_id` | 4-char hex string (e.g. `"4B50"`) or integer `1..65535` | Sets fleet group ID (persisted in NVS). Only nodes with matching `net_id` communicate. |
| `report_interval_ms` | `2000 .. 60000` | Sets telemetry broadcast and phone snapshot interval (default `5000`). |
| `lora_region` | `"AU915"`, `"EU868"`, or `"US915"` (case-insensitive) | **Persisted in NVS.** Sets regional ISM plan and immediately retunes SX1262 LoRa radio. If `lora_freq_hz` is omitted, automatically switches frequency to the region default (`916.800` / `869.525` / `906.875 MHz`) and clamps `lora_tx_power_dbm` if needed. |
| `broadcast_lora_region` | `"AU915"`, `"EU868"`, or `"US915"` | Applies `lora_region` locally (saved to NVS), broadcasts `CTRL_CMD_SET_LORA_REGION` over BLE Mesh + current-region LoRa so all reachable Slaves switch and save to NVS, then retunes the local radio. |
| `lora_mode` | `"AUTO"`, `"FORCE_ON"`, or `"LORA_ONLY"` | `"AUTO"`: Master listens on LoRa only when a Slave misses BLE >20s and Slaves transmit LoRa only on BLE loss; `"FORCE_ON"`: forces LoRa active alongside BLE; `"LORA_ONLY"`: forces LoRa every 5s and mutes Slave BLE telemetry (transient, resets to `"AUTO"` on reboot). |
| `broadcast_lora_mode` | `"AUTO"`, `"FORCE_ON"`, or `"LORA_ONLY"` | Applies `lora_mode` locally **and** broadcasts a signed mesh control packet over BLE Mesh + LoRa so all reachable Slaves switch mode together. |
| `lora_tx_power_dbm` | `2 .. 27` (or `2 .. 14` in `EU868` outside `869.400–869.650 MHz`) | Sets FEM output power in dBm (default `22`; automatically clamped to regional sub-band limit). |
| `lora_freq_hz` | Region-dependent Hz (`863000000 .. 928000000`) | Sets exact LoRa center frequency in Hz. If written alongside `lora_region`, validated against that region's band; if written alone outside the current band, auto-infers `EU868` or `US915` (returns `invalid lora_freq_hz` if outside all supported bands). |
| `epoch_ms` | Unix timestamp in ms | Seeds ESP32 system RTC if GPS UTC has not locked yet. |
| `request_snapshot` | `true` | Immediately pushes a fresh chunked JSON array on `Telemetry Stream`. |
| `request_diag` | `true` | Immediately pushes a fresh chunked diagnostics object on `7a1f0005-...`. |
| `lora_tx_test` | `true` | Fires a single blocking LoRa TX self-test packet and updates `lora_tx_ok`/`lora_tx_fail`. |
| `reboot` | `true` | Sends ACK notification, then restarts ESP32 after 250 ms. |
| `power_off` | `true` | Sends ACK notification, shows a shutdown banner on TFT, and puts this node into deep sleep (~15–25 µA) after ~350 ms. Hold `USER` (`GPIO0`) for `1.5 s` to power back ON. |
| `broadcast_power_off` | `true` | Sends ACK notification, broadcasts `CTRL_CMD_POWER_OFF` (`0x03`) over BLE Mesh + LoRa for ~900 ms so reachable peers relay and sleep too, then puts the connected Master into deep sleep. |

### Supported LoRa Regions & Regulatory Defaults

| Region Code | Area | Allowed Band (`lora_freq_hz`) | Default Frequency | Max TX Power (`lora_tx_power_dbm`) |
|---|---|---|---|---|
| `"AU915"` *(default)* | Australia / LATAM | `915,000,000 .. 928,000,000` Hz | `916,800,000` Hz (`916.800 MHz`) | `27` dBm |
| `"EU868"` | France / Europe | `863,000,000 .. 870,000,000` Hz | `869,525,000` Hz (`869.525 MHz`) | `27` dBm inside `869.400–869.650 MHz` (10% duty cycle); `14` dBm elsewhere (1% duty cycle) |
| `"US915"` | North America | `902,000,000 .. 928,000,000` Hz | `906,875,000` Hz (`906.875 MHz`) | `27` dBm |

> **Mobile App Implementation Guide (Region Selector):**
> - **Recommended UX:** Present a region selector (`AU915`, `EU868 (Europe/France)`, `US915`) populated from `Config READ` (`lora_region`).
> - To configure only the connected node (e.g., an already-paired tracker), write `{"lora_region": "EU868"}` — firmware automatically sets `869525000` Hz, saves to NVS, and notifies back the updated `Config` ACK + `Device Info`.
> - To provision a whole fleet in France/Europe while Nodes are in BLE range, write `{"broadcast_lora_region": "EU868"}` to the connected Master. Nodes that were temporarily out of range will only hear LoRa after switching, so any standalone unit can also be switched directly via BLE Config (`{"lora_region": "EU868"}`).
>
> **Soft Power Off & Wake Behavior (Mobile App Note):**
> - Writing `{"power_off": true}` puts the connected tracker into deep sleep (cuts `Vext` to GNSS/TFT, cold-sleeps SX1262 + FEM) after ~350 ms so the `NOTIFY` ACK arrives cleanly; expect a BLE `gattserverdisconnected` event immediately afterward.
> - Writing `{"broadcast_power_off": true}` sends a flood control frame across both BLE Mesh and LoRa for ~900 ms before the Master itself sleeps.
> - To turn a sleeping tracker back ON, press and **hold `USER` (`GPIO0`) for 1.5 s** (an accidental short tap wakes briefly, sees release, and returns to deep sleep immediately).

### `NOTIFY` ACK Response (After `WRITE`)
```json
{
  "ok": true,
  "role": "MASTER",
  "net_id": "4B50",
  "report_interval_ms": 5000,
  "lora_region": "EU868",
  "lora_mode": "AUTO",
  "lora_tx_power_dbm": 22,
  "lora_freq_hz": 869525000
}
```
On validation or JSON parse error:
```json
{
  "ok": false,
  "error": "invalid lora_region"
}
```

---

## 6. Device Info & Status Characteristic (`7a1f0004-...`)

Plain UTF-8 JSON (`READ` / `NOTIFY`), single packet:

```json
{
  "v": 1,
  "id": "D41D8CD98F00B204E9800998ECF8427E",
  "name": "KOMPI-M-427E",
  "role": "MASTER",
  "fw": "0.2.3",
  "board": "heltec_wireless_tracker_v2",
  "battery": 87,
  "vbat_mv": 4050,
  "gps_fix": true,
  "sats": 8,
  "alt": 42.5,
  "lora_region": "AU915",
  "lora_freq_hz": 916800000,
  "lora_mode": "AUTO",
  "lora_state": "IDLE",
  "ble_peers": 6,
  "lora_peers": 1,
  "missing_peers": 0
}
```
- `lora_state` values: `"IDLE"`, `"RX_ON"`, `"TX_FALLBACK"`.

---

## 7. Client Reassembly Reference Snippets

### TypeScript / React Native (`react-native-ble-plx` / Web Bluetooth)
```ts
type ChunkBuffer = {
  msgId: number;
  total: number;
  parts: Map<number, Uint8Array>;
};

let rxBuf: ChunkBuffer | null = null;

export function onTelemetryNotify(bytes: Uint8Array): any[] | null {
  if (bytes.length < 3) return null;
  const msgId = bytes[0];
  const idx = bytes[1];
  const total = bytes[2];
  if (total === 0 || idx >= total) return null;

  if (!rxBuf || rxBuf.msgId !== msgId || rxBuf.total !== total) {
    rxBuf = { msgId, total, parts: new Map() };
  }
  rxBuf.parts.set(idx, bytes.slice(3));

  if (rxBuf.parts.size < rxBuf.total) return null;

  const fullLen = Array.from(rxBuf.parts.values()).reduce((a, b) => a + b.length, 0);
  const merged = new Uint8Array(fullLen);
  let offset = 0;
  for (let i = 0; i < rxBuf.total; i++) {
    const part = rxBuf.parts.get(i);
    if (!part) return null;
    merged.set(part, offset);
    offset += part.length;
  }
  rxBuf = null;

  const jsonStr = new TextDecoder("utf-8").decode(merged);
  return JSON.parse(jsonStr);
}
```

### Kotlin (Android)
```kotlin
class KompiTelemetryAssembler {
    private var currentMsgId = -1
    private var totalChunks = 0
    private var parts = arrayOfNulls<ByteArray>(0)
    private var receivedCount = 0

    fun onNotify(packet: ByteArray): String? {
        if (packet.size < 3) return null
        val msgId = packet[0].toInt() and 0xFF
        val idx = packet[1].toInt() and 0xFF
        val total = packet[2].toInt() and 0xFF
        if (total == 0 || idx >= total) return null

        if (msgId != currentMsgId || total != totalChunks) {
            currentMsgId = msgId
            totalChunks = total
            parts = arrayOfNulls(total)
            receivedCount = 0
        }
        if (parts[idx] == null) receivedCount++
        parts[idx] = packet.copyOfRange(3, packet.size)

        if (receivedCount < totalChunks) return null

        val out = java.io.ByteArrayOutputStream()
        for (i in 0 until totalChunks) {
            out.write(parts[i] ?: return null)
        }
        currentMsgId = -1
        return out.toString("UTF-8")
    }
}
```

### Swift (iOS CoreBluetooth)
```swift
final class KompiTelemetryAssembler {
    private var msgId: UInt8?
    private var total: Int = 0
    private var chunks: [Int: Data] = [:]

    func onNotify(_ data: Data) -> String? {
        guard data.count >= 3 else { return nil }
        let id = data[0]
        let idx = Int(data[1])
        let tot = Int(data[2])
        guard tot > 0, idx < tot else { return nil }

        if msgId != id || total != tot {
            msgId = id
            total = tot
            chunks.removeAll(keepingCapacity: true)
        }
        chunks[idx] = data.subdata(in: 3..<data.count)
        guard chunks.count == tot else { return nil }

        var combined = Data()
        for i in 0..<tot {
            guard let part = chunks[i] else { return nil }
            combined.append(part)
        }
        msgId = nil
        return String(data: combined, encoding: .utf8)
    }
}
```


---

## 8. BLE OTA Firmware Update (`7a1f0006-...` & `7a1f0007-...`)

Heltec Wireless Tracker V2 boards flashed with `v0.2.0`+ use the `default_8MB.csv` dual-OTA partition layout (`app0` / `app1`, 3.18 MB each) and pause BLE mesh scanning/advertising while flashing so BLE GATT throughput stays reliable. (Legacy V4.3 boards on `v0.1.x` use `default_16MB.csv`.)

### `OTA Control` (`7a1f0006-...`, `READ` / `WRITE` / `NOTIFY`)
Write UTF-8 JSON commands (must subscribe to `NOTIFY` first):

- **Start session:**
  ```json
  {"cmd": "start", "size": 684320, "crc32": "A1B2C3D4"}
  ```
  Device prepares `Update.begin(size, U_FLASH)` on `loop()` and notifies:
  ```json
  {"state": "ready", "chunk_size": 480, "window": 4, "mtu": 517, "max_size": 3342336, "fw": "0.2.3", "board": "heltec_wireless_tracker_v2"}
  ```
- **Commit after all bytes sent:**
  ```json
  {"cmd": "commit"}
  ```
  Device verifies total byte count and IEEE CRC-32, calls `Update.end(true)`, notifies `{"state":"done","received":684320,"crc32":"A1B2C3D4"}`, and reboots after ~450 ms.
- **Abort:**
  ```json
  {"cmd": "abort"}
  ```

### `OTA Data` (`7a1f0007-...`, `WRITE` / `WRITE_NR`)
Binary frames structured as:

```text
Bytes 0..3 (LE uint32)      Bytes 4..(N-1)
+-------------------------+----------------------------------+
| byte_offset             | raw firmware .bin chunk          |
+-------------------------+----------------------------------+
```

Send in windows of `window` chunks (first `window - 1` via `writeValueWithoutResponse`, last chunk of each window via `writeValueWithResponse`) and wait for a `NOTIFY` on `7a1f0006-...`:
- `{"state": "progress", "received": 3840, "total": 684320, "pct": 0}`
- `{"state": "resend", "expected_offset": 3840}` — rewind sender offset to `expected_offset` and resend.
- `{"state": "error", "code": "...", "detail": "..."}` — abort and retry cleanly.
