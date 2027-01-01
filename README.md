# Kompi Firmware

Unified ESP32-S3 firmware for the **Heltec Wireless Tracker V2** (`ESP32-S3FN8`, `8 MB` Flash, `SX1262` + `KCT8103L` FEM, `UC6580` L1+L5 GNSS, `0.96"` 160x80 color TFT).

Kompi builds a **multi-hop BLE Flood Mesh** with **multiple Masters**, streams live fleet telemetry to a mobile app or browser over **BLE GATT**, and automatically falls back to **Multi-Region LoRa** (`AU915` default, `EU868` for France/Europe, `US915` — runtime configurable with full PA/LNA control) whenever a tracker leaves BLE range.

> [!NOTE]
> The repository permanently switched from Heltec WiFi LoRa 32 V4.3 (`v0.1.x`) to **Heltec Wireless Tracker V2** starting in **`v0.2.0`**. The legacy `[env:heltec_wifi_lora_32_v4]` target remains in [`platformio.ini`](platformio.ini) only as a frozen historical reference.

---

## Flashing a Brand-New Wireless Tracker V2 on an Apple MacBook (First-Time Setup)

Every brand-new Tracker V2 only needs **one USB flash** to install the Kompi firmware and `default_8MB.csv` dual-OTA partition table. After that, all future firmware updates can be done wirelessly via **BLE OTA** from your phone or laptop!

### 1. Download the Repository Files
Choose **either** method:
- **Option A — Download ZIP (no Git needed):**
  1. Open [`https://github.com/nadeeofthings/kompi-firmware`](https://github.com/nadeeofthings/kompi-firmware) in Safari or Chrome.
  2. Click the green **`<> Code`** button → **`Download ZIP`**.
  3. Double-click `kompi-firmware-main.zip` in Finder to unzip it.
- **Option B — Git Clone:**
  ```bash
  git clone https://github.com/nadeeofthings/kompi-firmware.git
  cd kompi-firmware
  ```

### 2. Run the One-Command Mac Setup & Flash Script
1. Open the macOS **Terminal** app (`Cmd + Space`, type `Terminal`, press `Enter`).
2. `cd` into the unzipped folder (tip: type `cd ` with a trailing space, drag the `kompi-firmware-main` folder from Finder into Terminal, and press `Enter`).
3. Plug your **Heltec Wireless Tracker V2** into your MacBook with a **data-capable USB-C cable** *(Apple charging-only cables lack data wires and won't show a serial port)*. No extra USB driver is needed on macOS — ESP32-S3 native USB-CDC shows up as `/dev/cu.usbmodem*`.
4. Run:
   ```bash
   bash scripts/flash_mac.sh
   ```

What [`scripts/flash_mac.sh`](scripts/flash_mac.sh) does automatically (Apple Silicon M1–M4 & Intel):
- Verifies Python 3 (and tells you if Apple's `xcode-select --install` prompt is needed).
- Creates an isolated `.pio-venv/` inside the repo folder and installs PlatformIO cleanly without modifying system Python.
- Compiles firmware `v0.2.3` (`heltec_wireless_tracker_v2`).
- Auto-detects `/dev/cu.usbmodem*`, flashes the 8 MB dual-OTA partitions + firmware, and offers to flash additional Tracker V2 boards back-to-back.

<details>
<summary>Mac script options & USB troubleshooting tips</summary>

```bash
# Open live 115200 baud serial logs right after flashing
bash scripts/flash_mac.sh --monitor

# Wipe saved NVS settings (role/Net ID) before flashing
bash scripts/flash_mac.sh --erase

# Specify a port manually
bash scripts/flash_mac.sh --port /dev/cu.usbmodem1101
```

If macOS doesn't detect the board or flashing fails to connect:
1. Make sure you're using a **USB-C data cable** (try a different port/cable if `/dev/cu.usbmodem*` doesn't appear).
2. Force ROM bootloader mode: **hold the `USER` (`GPIO0`) button**, **tap & release `RST`**, then **release `USER`** and re-run `bash scripts/flash_mac.sh`.

</details>

### 3. Future Updates via Wireless BLE OTA
Once a Tracker V2 is flashed over USB once:
1. Open **`https://nadeeofthings.github.io/kompi-firmware/`** in Chrome (Android/macOS) or Bluefy (iOS).
2. Connect to `KOMPI-S-XXXX` or `KOMPI-M-XXXX`.
3. Click **Load Latest Online Firmware** → **Flash via BLE OTA**.

---

## Architecture Overview

Every tracker runs the **same firmware binary**. Nodes default to `SLAVE` and can be switched between `SLAVE` and `MASTER` at runtime via BLE (phone app / Web Bluetooth debugger) or the USB Serial CLI. Role and RF settings persist across reboots in ESP32 NVS.

```mermaid
flowchart LR
    S["Slave Nodes (KOMPI-S-XXXX)\nUC6580 L1+L5 GNSS + BLE Mesh + Auto LoRa TX"]
    M1["Master Node #1 (KOMPI-M-XXXX)\nBLE Mesh Relay + Auto LoRa RX"]
    M2["Master Node #2 (KOMPI-M-XXXX)\nMulti-Master Sync"]
    P["Phone App / Web Debugger\nBLE GATT Service 7a1f0001-..."]

    S -- "BLE Flood Mesh (2.4 GHz, TTL=4)\n5s telemetry" --> M1
    S -- "BLE Flood Mesh" --> M2
    S -. "Multi-Region LoRa Fallback\n(AU915 916.8 / EU868 869.525 MHz)" .-> M1
    M1 <-- "BLE Mesh Sync (TTL=3)\nRelays LoRa-heard Slaves" --> M2
    M1 == "BLE GATT JSON Array + Diagnostics\n(7a1f0002 / 7a1f0005)" ==> P
```

### Key Capabilities

- **Multi-Hop BLE Flood Mesh:**
  - Uses NimBLE time-sliced Legacy Advertising (`110 ms` TX bursts, Manufacturer Data Company ID `0x4B50`) paired with continuous Passive Scanning.
  - 27-byte compact binary mesh frames (`0x11` Telemetry, `0x12` Master Beacon, `0x13` Control, `0x14` Node Info / FW version; includes GPS altitude in `0.5 m` steps), `TTL = 4`, 64-entry seen-packet cache (`30 s` expiry), and `15–60 ms` relay jitter.
- **Multi-Master Synchronization & Failover:**
  - Any node configured as `MASTER` relays packets received over LoRa back onto the BLE Flood Mesh (`TTL = 3`), keeping all Masters synchronized.
  - A phone connected to *any* Master receives the full fleet position array.
- **Automatic Multi-Region LoRa Fallback & Recovery (`AU915`, `EU868`, `US915`):**
  - **Radio Parameters:** Default `AU915` (`916.8 MHz`, max `27 dBm`), configurable at runtime via BLE or Serial to **`EU868`** for France/Europe (`869.525 MHz` — 10% duty cycle sub-band up to `27 dBm`, auto-clamped to `14 dBm` outside `869.400–869.650 MHz`) or **`US915`** (`906.875 MHz`, max `27 dBm`). Modulation: `SF9`, `BW 125 kHz`, `CR 4/5`, Sync Word `0x34`, default `22 dBm`.
  - **Slave Behavior:** Listens for Master BLE beacons. If no Master is heard over BLE for `20 s`, it wakes the SX1262 + FEM TX PA (`8 s` interval + jitter) and automatically puts LoRa back to sleep when BLE returns.
  - **Master Behavior:** Keeps LoRa in sleep until any known Slave goes missing from BLE for `20 s`, then enables SX1262 RX + FEM RX LNA. Returns LoRa to sleep once all active peers return over BLE (inactive peers expire after `10 min`).
- **Onboard 0.96" Color TFT Display (`ST7735S`, `160x80`):**
  - Displays node name, role (`MASTER`/`SLAVE`), battery `%` + mV, GPS fix, satellite count, altitude, BLE/LoRa/Missing peer counts, RF state, and live BLE OTA progress.
  - Short-press `USER` (`GPIO0`) to toggle the screen ON/OFF (auto-sleeps after `60 s` without affecting GNSS power); hold `USER` for `3 s` to power off (deep sleep) with a countdown progress bar; hold `USER` for `1.5 s` when OFF to power back ON.
- **Soft Power Off & Wake Guard (`Deep Sleep`):**
  - Holding `USER` (`GPIO0`) for `3 s` cuts `Vext` (GNSS/TFT), cold-sleeps SX1262 + FEM, and enters ESP32-S3 deep sleep (~`15–25 µA`). A countdown progress bar starts after `350 ms` (`Release to cancel`).
  - From deep sleep, hold `USER` (`GPIO0`) for **`1.5 s`** (`POWERING ON` progress bar) to turn ON — accidental short pocket taps go right back to sleep.
  - Also supports single-device (`power_off`) and fleet-wide (`broadcast_power_off`) remote shutdown over BLE/LoRa and Serial CLI (`poweroff` / `poweroff all`).
- **Phone BLE GATT Server (`ESP32-S3`):**
  - Concurrent with the BLE Flood Mesh. Streams a chunked UTF-8 JSON array matching [`json-format.json`](json-format.json), single-packet device status, remote configuration/commands, under-the-hood radio diagnostics, and wireless BLE OTA updates.

---

## Hardware & Pinout (Heltec Wireless Tracker V2)

### Specifications

- **MCU:** `ESP32-S3FN8` (`8 MB` Flash, **no PSRAM**, native USB-CDC)
- **LoRa Radio:** `SX1262` + `KCT8103L` PA/LNA FEM (up to ~`28 dBm`)
- **GNSS:** Integrated dual-band L1+L5 `UC6580` (`UART1` @ `115200` baud; GPS / GLONASS / BDS / Galileo / QZSS / NAVIC)
- **Display:** `0.96"` `160x80` `ST7735S` SPI Color TFT (`FSPI`, independent of LoRa's `HSPI`)
- **Partitions:** `default_8MB.csv` (dual `3.18 MB` OTA app slots `app0` / `app1`)

### Pin Map ([`include/board_pins.h`](include/board_pins.h))

| Subsystem | Signal | GPIO | Notes |
|---|---|---|---|
| **SX1262 (SPI / `HSPI`)** | `NSS` / `SCK` / `MOSI` / `MISO` | `8` / `9` / `10` / `11` | Dedicated SPI bus |
| **SX1262 (Ctrl)** | `RST` / `BUSY` / `DIO1` | `12` / `13` / `14` | `DIO2` RF switch (`CPS`), `DIO3` 1.8 V TCXO |
| **FEM (`KCT8103L`)** | `VFEM_Ctrl` / `PA_CSD` / `PA_CTX` | `7` / `4` / `5` | `GPIO7` HIGH = FEM rail ON; `GPIO4` HIGH = enable; `GPIO5` HIGH = TX, LOW = RX LNA |
| **UC6580 GNSS** | `RX` / `TX` / `RST` / `PPS` | `33` / `34` / `35` / `36` | `115200` baud (`ESP32 RX <- GPS TX`, `ESP32 TX -> GPS RX`) |
| **Switched Power (`Vext`)** | `Vext_Ctrl` | `3` | **Active HIGH** (`GPIO3` HIGH powers both UC6580 GNSS and TFT) |
| **Battery ADC** | `ADC_Ctrl` / `VBAT_Read` | `2` / `1` | `GPIO2` (`INPUT_PULLUP`) enables divider (`390k / 100k`, `VBAT = VADC * 4.9`) |
| **ST7735S TFT (`FSPI`)** | `CS` / `RST` / `DC` / `SCK` / `MOSI` / `BL` | `38` / `39` / `40` / `41` / `42` / `21` | `XSTART=0, YSTART=24`, landscape `160x80`, non-inverted |
| **Button & LED** | `USER_BTN` / `STATUS_LED` | `0` / `18` | Short-press `GPIO0`: TFT toggle; Hold `3 s`: Power Off; Hold `1.5 s` (OFF): Power On |

### Status LED Patterns (`GPIO18` — 3.0 s Cycle)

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
| [`platformio.ini`](platformio.ini) | PlatformIO build environments (`heltec_wireless_tracker_v2` default, `native`, frozen `heltec_wifi_lora_32_v4`) |
| [`scripts/flash_mac.sh`](scripts/flash_mac.sh) | One-command macOS Python/PlatformIO setup & USB flasher |
| [`include/`](include/) | [`board_pins.h`](include/board_pins.h), [`config.h`](include/config.h), [`protocol.h`](include/protocol.h) |
| [`src/`](src/) | Firmware modules: BLE Mesh, BLE GATT Server, LoRa/FEM driver, UC6580 GPS, ST7735S TFT UI, Tracker Engine, NVS Storage, Battery ADC, CLI |
| [`test/test_kompi_core.cpp`](test/test_kompi_core.cpp) | Host-native unit tests (packet codec, FEM power tables, flood cache, failover, BLE chunking, OTA CRC32, LED patterns) |
| [`docs/BLE_APP_PROTOCOL.md`](docs/BLE_APP_PROTOCOL.md) | Complete mobile app BLE GATT & JSON framing specification (with TypeScript, Kotlin, & Swift snippets) |
| [`json-format.json`](json-format.json) | Canonical per-device JSON schema expected by the phone app |
| [`tools/kompi-debugger.html`](tools/kompi-debugger.html) | Standalone Web Bluetooth debugger PWA, live Leaflet fleet map, RF diagnostics, and BLE OTA updater |

---

## Developer Quick Start (Linux / macOS / CI)

### Build, Flash, and Monitor (PlatformIO)

```bash
pio run -e heltec_wireless_tracker_v2
pio run -e heltec_wireless_tracker_v2 -t upload
pio device monitor -b 115200
```

### Run Native Unit Tests (Host)

```bash
g++ -std=c++17 -Wall -Wextra -Werror -DKOMPI_NATIVE_TEST -DKOMPI_BOARD_TRACKER_V2 \
  -Iinclude -Isrc \
  src/protocol.cpp src/ble_chunker.cpp src/tracker_engine.cpp src/ota_manager.cpp src/status_led.cpp test/test_kompi_core.cpp \
  -o /tmp/kompi_tests && /tmp/kompi_tests
```

### Launch Web Bluetooth Debugger & BLE OTA PWA

Open **`https://nadeeofthings.github.io/kompi-firmware/`** in **Chrome** (Android / macOS / Linux) or **Bluefy** (iOS). Install to your home screen via **Install App** for offline field use.

Local LAN fallback (no PWA install):
```bash
python3 tools/serve_https.py
```

---

## BLE Phone Protocol Summary

**Service UUID:** `7a1f0001-4b4f-4d50-4900-000000000001`

| Characteristic | UUID | Properties | Function |
|---|---|---|---|
| Telemetry Stream | `7a1f0002-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Chunked (`[msg_id, idx, total]`) UTF-8 JSON array of fleet devices |
| Config & Command | `7a1f0003-4b4f-4d50-4900-000000000001` | `READ`, `WRITE`, `NOTIFY` | Read config, write JSON settings/commands (`role`, `broadcast_lora_mode`, `lora_tx_test`, etc.), receive ACK |
| Device Info | `7a1f0004-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Single-packet local node status (`fw`, `board`, `role`, `gps_fix`, `lora_state`, `vbat_mv`, `mtu`, peer counts) |
| Diagnostics Stream | `7a1f0005-4b4f-4d50-4900-000000000001` | `READ`, `NOTIFY` | Chunked (`[msg_id, idx, total]`) RF counters and per-peer link breakdown |
| OTA Control | `7a1f0006-4b4f-4d50-4900-000000000001` | `READ`, `WRITE`, `NOTIFY` | BLE OTA JSON handshake (`start`, `commit`, `abort`, `status`) & progress/resend/error ACKs |
| OTA Data | `7a1f0007-4b4f-4d50-4900-000000000001` | `WRITE`, `WRITE_NR` | Binary firmware chunks (`[offset_le32] + payload`) |

Each object in the `Telemetry Stream` JSON array follows [`json-format.json`](json-format.json):

```json
[
  {
    "v": 1,
    "fw": "0.2.3",
    "id": "D41D8CD98F00B204E9800998ECF8427E",
    "lat": 43.123456,
    "lon": 0.123456,
    "alt": 42.5,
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
| `diag` | Run hardware self-check (MCU, Flash, VBAT, ST7735S TFT, UC6580 GPS UART/NMEA, BLE counters, LoRa TX self-test) |
| `status` | Print local `Device Info` JSON snapshot |
| `json` | Print current fleet JSON telemetry array |
| `role master` / `role slave` | Set node role and save to NVS |
| `region au915\|eu868\|us915` | Set local LoRa region (`AU915`, `EU868` `869.525 MHz` for France/EU, `US915`) and save to NVS |
| `region all au915\|eu868\|us915` | Broadcast a fleet-wide LoRa region switch over BLE Mesh + LoRa (saved to NVS) |
| `lora auto` / `lora on` / `lora only` | Set local LoRa mode (`AUTO`, `FORCE_ON`, or `LORA_ONLY`) |
| `lora all auto` / `lora all on` / `lora all only` | Broadcast a fleet-wide LoRa mode change over BLE Mesh + LoRa |
| `lora txtest` | Trigger a single blocking LoRa TX hardware test frame |
| `poweroff` | Put this node into deep sleep (~15–25 µA; hold `USER` 1.5 s to wake) |
| `poweroff all` | Broadcast a fleet-wide shutdown over BLE Mesh + LoRa before sleeping |
| `debug on` / `debug off` | Toggle verbose runtime logging |
| `gps raw on` / `gps raw off` | Echo raw NMEA sentences from `UART1` |
| `net <hex4>` | Set 16-bit fleet network ID (e.g. `net 4B50`) and save to NVS |
