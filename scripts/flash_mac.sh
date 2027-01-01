#!/usr/bin/env bash
set -euo pipefail

# Kompi Firmware - macOS Setup & First-Time USB Flash Script
# Target: Heltec Wireless Tracker V2 (ESP32-S3FN8, 8MB Flash)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENV_DIR="${REPO_DIR}/.pio-venv"
ENV_NAME="heltec_wireless_tracker_v2"

PORT=""
OPEN_MONITOR=0
ERASE_FLASH=0
BUILD_ONLY=0

if [ -t 1 ]; then
  C_BOLD=$'\033[1m'
  C_CYAN=$'\033[36m'
  C_GREEN=$'\033[32m'
  C_YELLOW=$'\033[33m'
  C_RED=$'\033[31m'
  C_RESET=$'\033[0m'
else
  C_BOLD="" C_CYAN="" C_GREEN="" C_YELLOW="" C_RED="" C_RESET=""
fi

info()  { printf "%s==>%s %s\n" "${C_CYAN}${C_BOLD}" "${C_RESET}" "$*"; }
ok()    { printf "%s[OK]%s %s\n" "${C_GREEN}${C_BOLD}" "${C_RESET}" "$*"; }
warn()  { printf "%s[!]%s  %s\n" "${C_YELLOW}${C_BOLD}" "${C_RESET}" "$*"; }
fail()  { printf "%s[ERR]%s %s\n" "${C_RED}${C_BOLD}" "${C_RESET}" "$*" >&2; exit 1; }

usage() {
  cat <<EOF
Kompi Firmware - macOS Setup & USB Flash Helper (Heltec Wireless Tracker V2)

Usage:
  bash scripts/flash_mac.sh [options]

Options:
  --port <device>   Use a specific serial port (e.g. /dev/cu.usbmodem1101)
  --monitor         Open 115200 baud serial monitor after flashing
  --erase           Erase entire 8 MB flash (wipes NVS settings) before flashing
  --build-only      Only set up environment and build firmware (no USB flash)
  -h, --help        Show this help message
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --port)
      [ $# -ge 2 ] || fail "Missing device path after --port"
      PORT="$2"
      shift 2
      ;;
    --monitor)
      OPEN_MONITOR=1
      shift
      ;;
    --erase)
      ERASE_FLASH=1
      shift
      ;;
    --build-only)
      BUILD_ONLY=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      fail "Unknown option: $1 (run with --help for usage)"
      ;;
  esac
done

OS_NAME="$(uname -s)"
ARCH_NAME="$(uname -m)"
info "Kompi Tracker V2 macOS Setup & Flasher (${OS_NAME} ${ARCH_NAME})"
if [ "${OS_NAME}" != "Darwin" ]; then
  warn "This helper is tuned for Apple macOS (continuing anyway on ${OS_NAME})."
fi

# 1. Verify working Python 3
PYTHON_BIN=""
for cand in python3 /opt/homebrew/bin/python3 /usr/local/bin/python3; do
  if command -v "${cand}" >/dev/null 2>&1; then
    # On macOS, /usr/bin/python3 can be a stub that triggers an Xcode CLT popup unless CLT is installed
    if [ "${cand}" = "python3" ] && [ "${OS_NAME}" = "Darwin" ]; then
      RESOLVED="$(command -v python3)"
      if [ "${RESOLVED}" = "/usr/bin/python3" ] && ! xcode-select -p >/dev/null 2>&1; then
        continue
      fi
    fi
    if "${cand}" -c "import venv, ensurepip" >/dev/null 2>&1; then
      PYTHON_BIN="$(command -v "${cand}")"
      break
    fi
  fi
done

if [ -z "${PYTHON_BIN}" ]; then
  cat >&2 <<'EOF'

Python 3 with venv support is required, and was not found.

On a MacBook, install Apple's Command Line Tools OR Homebrew Python:
  Option A (built-in macOS prompt):
    xcode-select --install

  Option B (if using Homebrew):
    brew install python

Once installation finishes, re-run:
  bash scripts/flash_mac.sh
EOF
  exit 1
fi
ok "Using Python: ${PYTHON_BIN} ($(${PYTHON_BIN} --version 2>&1))"

# 2. Create isolated PlatformIO virtual environment inside repo (.pio-venv)
if [ ! -x "${VENV_DIR}/bin/pio" ]; then
  info "Setting up isolated PlatformIO environment in ${VENV_DIR} (first run takes ~1-2 min)..."
  rm -rf "${VENV_DIR}"
  "${PYTHON_BIN}" -m venv "${VENV_DIR}"
  "${VENV_DIR}/bin/python" -m pip install --upgrade pip
  "${VENV_DIR}/bin/python" -m pip install platformio
  ok "PlatformIO installed in ${VENV_DIR}"
else
  ok "Reusing existing PlatformIO environment (${VENV_DIR})"
fi

PIO="${VENV_DIR}/bin/pio"

# 3. Build firmware first so toolchain downloads happen before/while plugging USB
info "Building Kompi firmware for Heltec Wireless Tracker V2..."
(cd "${REPO_DIR}" && "${PIO}" run -e "${ENV_NAME}")
ok "Firmware build complete: .pio/build/${ENV_NAME}/firmware.bin"

if [ "${BUILD_ONLY}" -eq 1 ]; then
  ok "Build-only mode complete."
  exit 0
fi

# 4. Detect Heltec Wireless Tracker V2 USB serial port
find_ports() {
  local p
  local -a found=()
  shopt -s nullglob
  for p in /dev/cu.usbmodem* /dev/cu.usbserial* /dev/cu.SLAB_USBtoUART* /dev/cu.wchusbserial* /dev/ttyACM* /dev/ttyUSB*; do
    found+=("$p")
  done
  shopt -u nullglob
  if [ ${#found[@]} -gt 0 ]; then
    printf "%s\n" "${found[@]}"
  fi
}

select_port() {
  local -a ports=()
  while IFS= read -r line; do
    [ -n "$line" ] && ports+=("$line")
  done < <(find_ports)

  if [ ${#ports[@]} -eq 0 ]; then
    echo ""
    warn "No Heltec Wireless Tracker V2 detected on USB yet."
    echo "  1. Plug your Wireless Tracker V2 into your MacBook using a DATA USB-C cable"
    echo "     (many charging-only USB-C cables have no data wires)."
    echo "  2. Wait 3 seconds — macOS supports ESP32-S3 USB-C natively (no driver needed)."
    echo "  3. Still not showing up? Put the board in bootloader mode:"
    echo "     Hold USER button (GPIO0) -> tap RST button -> release USER button."
    echo ""
    printf "Press ENTER once plugged in (or type a port path like /dev/cu.usbmodem1101): "
    read -r manual
    if [ -n "${manual}" ]; then
      echo "${manual}"
      return 0
    fi
    while [ ${#ports[@]} -eq 0 ]; do
      while IFS= read -r line; do
        [ -n "$line" ] && ports+=("$line")
      done < <(find_ports)
      if [ ${#ports[@]} -eq 0 ]; then
        printf "Still waiting for USB serial port... plug in cable and press ENTER: "
        read -r manual
        if [ -n "${manual}" ]; then
          echo "${manual}"
          return 0
        fi
      fi
    done
  fi

  if [ ${#ports[@]} -eq 1 ]; then
    echo "${ports[0]}"
    return 0
  fi

  echo "" >&2
  info "Multiple USB serial devices detected:" >&2
  local i=1
  for p in "${ports[@]}"; do
    printf "  [%d] %s\n" "$i" "$p" >&2
    i=$((i + 1))
  done
  printf "Select port number [1]: " >&2
  read -r choice
  choice="${choice:-1}"
  if ! [[ "${choice}" =~ ^[0-9]+$ ]] || [ "${choice}" -lt 1 ] || [ "${choice}" -gt ${#ports[@]} ]; then
    fail "Invalid port selection: ${choice}"
  fi
  echo "${ports[$((choice - 1))]}"
}

flash_one_board() {
  local target_port="$1"
  [ -e "${target_port}" ] || fail "Serial port does not exist: ${target_port}"
  ok "Found board on ${target_port}"

  if [ "${ERASE_FLASH}" -eq 1 ]; then
    info "Erasing 8 MB flash on ${target_port}..."
    (cd "${REPO_DIR}" && "${PIO}" run -e "${ENV_NAME}" -t erase --upload-port "${target_port}")
  fi

  info "Flashing Kompi Tracker V2 firmware + 8 MB OTA partition table to ${target_port}..."
  if ! (cd "${REPO_DIR}" && "${PIO}" run -e "${ENV_NAME}" -t upload --upload-port "${target_port}"); then
    warn "Upload failed. Try putting the board into ROM bootloader mode:"
    warn "  Hold USER button -> press & release RST -> release USER -> run again."
    return 1
  fi
  ok "Flashed ${target_port} successfully!"
}

if [ -n "${PORT}" ]; then
  flash_one_board "${PORT}"
else
  while true; do
    DETECTED_PORT="$(select_port)"
    flash_one_board "${DETECTED_PORT}"
    echo ""
    printf "Want to flash another Tracker V2 board? [y/N]: "
    read -r again
    case "${again}" in
      y|Y|yes|YES)
        info "Unplug the finished board, plug in the next Tracker V2, then press ENTER..."
        read -r _
        ;;
      *)
        break
        ;;
    esac
  done
fi

echo ""
ok "All done! Next steps:"
echo "  - Every Tracker V2 now has the 8 MB dual-OTA partition table installed."
echo "  - Future firmware updates can be pushed wirelessly over BLE OTA from:"
echo "    https://nadeeofthings.github.io/kompi-firmware/"
echo "  - Hold the USER button (GPIO0) for 3 seconds to power off; hold 1.5s to power back ON."
echo "  - Switch SLAVE <-> MASTER roles via the Web Debugger PWA, mobile app, or Serial CLI."

if [ "${OPEN_MONITOR}" -eq 1 ]; then
  MON_PORT="${PORT:-${DETECTED_PORT:-}}"
  info "Opening 115200 baud serial monitor on ${MON_PORT:-auto} (Ctrl-C to quit)..."
  if [ -n "${MON_PORT}" ]; then
    (cd "${REPO_DIR}" && "${PIO}" device monitor -b 115200 --port "${MON_PORT}")
  else
    (cd "${REPO_DIR}" && "${PIO}" device monitor -b 115200)
  fi
fi
