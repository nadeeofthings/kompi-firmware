# Kompi Firmware

Unified ESP32-S3 firmware for **Heltec WiFi LoRa 32 V4** (`V4.3` with `KCT8103L` FEM by default; `V4.2` `GC1109` supported via build flag) + **NEO-6M GPS**.

Kompi builds a **multi-hop BLE Flood Mesh** with **multiple Masters**, streams live fleet telemetry to a mobile app or browser over **BLE GATT**, and automatically falls back to **AU915 LoRa** (with full PA/LNA control) whenever a tracker leaves BLE range.

---

## Architecture Overview

Every tracker runs the **same firmware binary**. Nodes default to `SLAVE` and can be switched between `SLAVE` and `MASTER` at runtime via BLE (phone app / Web Bluetooth debugger), holding the `PRG` (`GPIO0`) button for 3 seconds, or the USB Serial CLI. Role and RF settings persist across reboots in ESP32 NVS.

```mermaid
flowchart LR
    S["Slave Nodes (KOMPI-S-XXXX)\nNEO-6M GPS + BLE Mesh + Auto LoRa TX"]
    M1["Master Node #1 (KOMPI-M-XXXX)\nBLE Mesh Relay + Auto LoRa RX"]
    M2["Master Node #2 (KOMPI-M-XXXX)\nMulti-Master Sync"]
    P["Phone App / Web Debugger\nBLE GATT Service 7a1f0001-..."]

    S -- "BLE Flood Mesh (2.4 GHz, TTL=4)\n5s telemetry" --> M1
    S -- "BLE Flood Mesh" --> M2
    S -. "AU915 LoRa Fallback (916.8 MHz)\nTX after 20s BLE loss" .-> M1
    M1 <-- "BLE Mesh Sync (TTL=3)\nRelays LoRa-heard Slaves" --> M2
    M1 == "BLE GATT JSON Array + Diagnostics\n(7a1f0002 / 7a1f0005)" ==> P
```

### Key Capabilities

- **Multi-Hop BLE Flood Mesh:**
  - Uses NimBLE time-sliced Legacy Advertising (`110 ms` TX bursts, Manufacturer Data Company ID `0x4B50`) paired with continuous Passive Scanning.
  - 26-byte compact binary mesh frames (`PKT_MAGIC_TELEMETRY = 0x12`), `TTL = 4`, 64-entry seen-packet cache (`30 s` expiry), and `15–60 ms` relay jitter.
- **Multi-Master Synchronization & Failover:**
  - Any node configured as `MASTER` relays packets received over LoRa back onto the BLE Flood Mesh (`TTL = 3`), keeping all Masters synchronized.
  - A phone connected to *any* Master receives the full fleet position array.
- **Automatic AU915 LoRa Fallback & Recovery:**
  - **Radio Parameters:** `916.8 MHz` (AU915), `SF9`, `BW 125 kHz`, `CR 4/5`, Sync Word `0x34`, default `22 dBm` (configurable `2..27 dBm`).
  - **Slave Behavior:** Listens for Master BLE beacons. If no Master is heard over BLE for `20 s`, it wakes the SX1262 + FEM TX PA (`8 s` interval + jitter) and automatically puts LoRa back to sleep when BLE returns.
  - **Master Behavior:** Keeps LoRa in sleep until any known Slave goes missing from BLE for `20 s`, then enables SX1262 RX + FEM RX LNA. Returns LoRa to sleep once all active peers return over BLE (inactive peers expire after `10 min`).
- **Phone BLE GATT Server (`ESP32-S3`):**
  - Concurrent with the BLE Flood Mesh. Streams a chunked UTF-8 JSON array matching [`json-format.json`](json-format.json), single-packet device status, remote configuration/commands, and under-the-hood radio diagnostics.
- **Remote Fleet Test Modes (`AUTO`, `FORCE_ON`, `LORA_ONLY`):**
  - Signed/CRC'd control flood packet (`PKT_MAGIC_CONTROL = 0x13`) propagates over both BLE Mesh and LoRa so an entire fleet can be switched into `LORA_ONLY` (mutes Slave BLE telemetry, transmits LoRa every `5 s`) for desk/bench testing without walking out of BLE range. Transient by design — reboots reset back to `AUTO`.

---

## Hardware & Pinout

### Supported Hardware

- **MCU / Radio Board:** Heltec WiFi LoRa 32 **V4.3** (`ESP32-S3R2`, `16 MB` Flash, `2 MB` Quad-SPI PSRAM `qio_qspi`, SX1262 + `KCT8103L` FEM, headless / optional SSD1315 OLED)
- **GPS Module:** `NEO-6M` (UART1 @ `9600` baud)
- **USB:** Native ESP32-S3 USB-CDC (`115200` baud)

> [!IMPORTANT]
> **Heltec V4.3 (`KCT8103L`) vs V4.2 (`GC1109`) FEM Selection:**
> Check the LoRa FEM chip silkscreen on your board:
> - **V4.3 (`8103` / `KCT8103L`, default):** `platformio.ini` defines `-DUSE_KCT8103L_PA`. `GPIO5` drives `PA_CTX` (`HIGH` = TX PA, `LOW` = RX LNA) and `SX1262 DIO2` drives `PA_CPS`.
> - **V4.2 (`GC1109`):** Change `-DUSE_KCT8103L_PA` to `-DUSE_GC1109_PA` in [`platformio.ini`](platformio.ini). `GPIO46` drives `PA_CPS` and `DIO2` drives `PA_CTX`.

### Pin Map ([`include/board_pins.h`](include/board_pins.h))

| Subsystem | Signal | GPIO | Notes |
|---|---|---|---|
| **SX1262 (SPI)** | `NSS` / `SCK` / `MOSI` / `MISO` | `8` / `9` / `10` / `11` | Dedicated SPI bus |
| **SX1262 (Ctrl)** | `RST` / `BUSY` / `DIO1` | `12` / `13` / `14` | `DIO2` RF switch, `DIO3` 1.8 V TCXO |
| **FEM (`KCT8103L` / `GC1109`)** | `VFEM_Ctrl` / `PA_CSD` | `7` / `2` | `GPIO7` HIGH = 3.3 V FEM rail ON; `GPIO2` HIGH = chip enable |
| **FEM TX/RX Ctrl** | `PA_CTX` (V4.3) / `PA_CPS` (V4.2) | `5` (V4.3) / `46` (V4.2) | `GPIO5` HIGH = TX PA, LOW = RX LNA on V4.3 |
| **NEO-6M GPS** | `RX` / `TX` (`UART1`) | `39` / `38` | `9600` baud (`ESP32 RX <- GPS TX`, `ESP32 TX -> GPS RX`) |
| **GNSS Power / Ctrl** | `VGNSS_Ctrl` / `WAKEUP` / `PPS` / `RST` | `34` / `40` / `41` / `42` | `GPIO34` active LOW P-MOSFET |
| **Battery ADC** | `ADC_Ctrl` / `VBAT_Read` | `37` / `1` | `GPIO37` HIGH enables divider (`390k / 100k`, `VBAT = VADC * 4.9`) |
| **Button & LED** | `USER_BTN` (`PRG`) / `STATUS_LED` | `0` / `35` | Hold `GPIO0` 3 s to toggle `SLAVE`/`MASTER`; White LED encodes BLE / LoRa / No Signal + Low Battery (see below) |
| **OLED (Optional)** | `SDA` / `SCL` / `RST` / `VEXT` | `17` / `18` / `21` / `36` | Auto-probed on I2C `0x3C`; skipped cleanly on headless boards |

### Status LED Patterns (`GPIO35`, White LED — 3.0 s Cycle)

| State | Pattern in 3.0 s Cycle | Timing |
|---|---|---|
| **BLE Active** | `•              ` *(1 short blip)* | `120 ms` ON |
| **LoRa Active** | `• •            ` *(2 medium blinks)* | `180 ms` ON, `150 ms` OFF, `180 ms` ON |
| **No Signal** | `▬▬▬▬▬          ` *(1 long pulse)* | `1000 ms` ON |
| **+ Low Battery overlay** (`≤ 20%`, clears `≥ 25%`) | `...      •••   ` *(added at `1.7 s` in any state above)* | `50 ms` ON / `70 ms` OFF × 3 |
| **BLE OTA Flashing** | `• • • • • • • •` *(continuous rapid blink)* | `150 ms` ON / `150 ms` OFF |

---

## Repository Layout

| Path | Description |
|---|---|
| [`platformio.ini`](platformio.ini) | PlatformIO build environments (`heltec_wifi_lora_32_v4` and `native`) |
| [`include/`](include/) | [`board_pins.h`](include/board_pins.h), [`config.h`](include/config.h), [`protocol.h`](include/protocol.h) |
| [`src/`](src/) | Firmware modules: BLE Mesh, BLE GATT Server, LoRa/FEM driver, GPS, Tracker Engine, NVS Storage, Battery ADC, CLI |
| [`test/test_kompi_core.cpp`](test/test_kompi_core.cpp) | Host-native unit tests (packet codec, FEM power table, flood cache, failover, BLE chunking, control broadcast) |
| [`docs/BLE_APP_PROTOCOL.md`](docs/BLE_APP_PROTOCOL.md) | Complete mobile app BLE GATT & JSON framing specification (with TypeScript & Kotlin snippets) |
| [`docs/FIRMWARE_PLAN.md`](docs/FIRMWARE_PLAN.md) | Initial firmware design & state-machine plan |
| [`json-format.json`](json-format.json) | Canonical per-device JSON schema expected by the phone app |
| [`tools/kompi-debugger.html`](tools/kompi-debugger.html) | Standalone Web Bluetooth debugger, live Leaflet fleet map, RF diagnostics, and fleet LoRa test UI |
| [`tools/serve_https.py`](tools/serve_https.py) | Minimal HTTPS static server (`:8443`) for testing Web Bluetooth from phones on LAN |
| [`resources/`](resources/) | Hardware pinmap ([`V4_pinmap.png`](resources/V4_pinmap.png)) and Heltec V4.2 schematics (`PDF`) |

---

## Quick Start

### 1. Build & Flash Firmware (PlatformIO)

```bash
# Build firmware
pio run -e heltec_wifi_lora_32_v4

# Flash to connected board and open serial monitor (115200 baud)
pio run -e heltec_wifi_lora_32_v4 -t upload
pio device monitor -b 115200
```

### 2. Run Native Unit Tests (Host)

Run via PlatformIO:

```bash
pio test -e native
```

Or compile and execute directly with `g++`:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -DKOMPI_NATIVE_TEST \
  -Iinclude -Isrc \
  src/protocol.cpp src/ble_chunker.cpp src/tracker_engine.cpp test/test_kompi_core.cpp \
  -o /tmp/kompi_tests && /tmp/kompi_tests
```

### 3. Launch the Web Bluetooth Phone Debugger & BLE OTA Updater (Installable PWA)

**Option A — GitHub Pages (Recommended for phones & field use):**

Open `https://nadeeofthings.github.io/kompi-firmware/` in **Chrome** (Android / Desktop) or **Bluefy** (iOS). Because GitHub Pages serves a trusted HTTPS origin with a Web App Manifest and Service Worker (`tools/manifest.webmanifest`, `tools/sw.js`), Android Chrome lets you tap **Install App** (or **⋮ → Add to Home screen → Install**) to install it as a standalone home-screen app that launches offline in the field.

> [!NOTE]
> One-time GitHub setup: In your repository on GitHub, go to **Settings → Pages → Build and deployment → Source** and select **GitHub Actions** (GitHub Pages requires a public repository on free GitHub plans).

**Option B — Local LAN HTTPS fallback (browser-only, no PWA install):**

```bash
python3 tools/serve_https.py
```

Open `https://<your-lan-ip>:8443/kompi-debugger.html` and accept the self-signed certificate warning (Chrome disables PWA installation on self-signed HTTPS origins).

From the debugger you can:
- Connect to any `KOMPI-M-XXXX` or `KOMPI-S-XXXX` node
- View live fleet positions on a map and raw reassembled JSON (with firmware version `fw`)
- Inspect under-the-hood counters (`Diagnostics Stream` — GPS bytes/CRC, BLE bursts/RX, LoRa TX/RX/DIO1/RSSI/SNR, per-peer link health)
- Switch node roles (`MASTER` / `SLAVE`) and trigger fleet-wide `AUTO`, `FORCE_ON`, or `LORA_ONLY` tests
- **Flash firmware wirelessly via BLE OTA** (`7a1f0006` / `7a1f0007`) — either click **Load Latest Online Firmware** (auto-built on GitHub Pages) or pick a local `firmware.bin`

> [!IMPORTANT]
> Flash `v0.1.0`+ **once over USB** first so the board picks up the `default_16MB.csv` dual-OTA partition table (`app0` / `app1`). After that, future firmware updates can be done wirelessly over BLE from your phone.

---

## BLE Phone Protocol Summary

**Service UUID:** `7a1f0001-4b4f-4d50-4900-000000000001`

| Characteristic | UUID | Properties | Function |
|---|---|---|---|
| Telemetry Stream | `7a1f0002-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Chunked (`[msg_id, idx, total]`) UTF-8 JSON array of fleet devices |
| Config & Command | `7a1f0003-4b4f-4d50-4900-000000000001` | `READ`, `WRITE`, `NOTIFY` | Read config, write JSON settings/commands (`role`, `broadcast_lora_mode`, `lora_tx_test`, etc.), receive ACK |
| Device Info | `7a1f0004-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Single-packet local node status (`fw`, `role`, `gps_fix`, `lora_state`, `vbat_mv`, `mtu`, peer counts) |
| Diagnostics Stream | `7a1f0005-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Chunked (`[msg_id, idx, total]`) RF counters and per-peer link breakdown |
| OTA Control | `7a1f0006-4b4f-4d50-4900-000000000001` | `READ`, `WRITE`, `NOTIFY` | BLE OTA JSON handshake (`start`, `commit`, `abort`) & progress/resend/error ACKs |
| OTA Data | `7a1f0007-4b4f-4d50-4900-000000000001` | `WRITE`, `WRITE_NR` | Binary firmware chunks (`[offset_le32] + payload`) |

Each object in the `Telemetry Stream` JSON array follows [`json-format.json`](json-format.json):

```json
[
  {
    "v": 1,
    "fw": "0.1.1",
    "id": "D41D8CD98F00B204E9800998ECF8427E",
    "lat": 43.123456,
    "lon": 0.123456,
    "battery": 87,
    "timestamp": 1764240000000
  }
]
```

See [`docs/BLE_APP_PROTOCOL.md`](docs/BLE_APP_PROTOCOL.md) for the complete specification and mobile client reassembly examples.

---

## USB Serial CLI (`115200` baud)

| Command | Description |
|---|---|
| `help` | List all available commands |
| `diag` | Run hardware self-check (MCU, Flash/PSRAM, VBAT, OLED probe, GPS UART/NMEA, BLE counters, LoRa TX self-test) |
| `status` | Print local `Device Info` JSON snapshot |
| `json` | Print current fleet JSON telemetry array |
| `role master` / `role slave` | Set node role and save to NVS |
| `lora auto` / `lora on` / `lora only` | Set local LoRa mode (`AUTO`, `FORCE_ON`, or `LORA_ONLY`) |
| `lora all auto` / `lora all on` / `lora all only` | Broadcast a fleet-wide LoRa mode change over BLE Mesh + LoRa |
| `lora txtest` | Trigger a single blocking LoRa TX hardware test frame |
| `debug on` / `debug off` | Toggle verbose runtime logging |
| `gps raw on` / `gps raw off` | Echo raw NMEA sentences from `UART1` |
| `net <hex4>` | Set 16-bit fleet network ID (e.g. `net 4B50`) and save to NVS |
