#!/bin/bash
# flash_llc.sh - flash the ESP32 llc firmware from the Jetson over its USB cable (no disassembly).
#
#   1. On the PC, in VS Code PlatformIO, select env:llc and press Build (the check mark), not Upload.
#   2. Copy the app image and this script to the Jetson (PowerShell):
#        scp E:\Projects\rover1\firmware\.pio\build\llc\firmware.bin E:\Projects\rover1\tools\flash_llc.sh steve@192.168.1.131:~
#   3. On the Jetson: stop the rover launch (Ctrl+C), then
#        bash ~/flash_llc.sh            (or: bash ~/flash_llc.sh path/to/firmware.bin)
#
# Only the app partition (0x10000) is written. The bootloader and partition table already on the board
# stay as they are; that's fine as long as platformio.ini keeps the same platform and partitions.
#
# NEW or replaced board: flash the whole image once instead (bootloader + partition table + app, at 0x0):
#   scp E:\Projects\rover1\firmware\.pio\build\llc\firmware.factory.bin steve@192.168.1.131:~
#   bash ~/flash_llc.sh ~/firmware.factory.bin
# A file name ending in factory.bin is written at 0x0; anything else at 0x10000.
# Needs esptool once: sudo apt install esptool
set -euo pipefail

BIN="${1:-$HOME/firmware.bin}"
PORT="${PORT:-/dev/rover1_llc}"

[ -f "$BIN" ] || { echo "No firmware file at $BIN"; exit 1; }
[ -e "$PORT" ] || { echo "No $PORT. Is the ESP32 plugged in?"; exit 1; }
if command -v fuser >/dev/null && fuser "$PORT" >/dev/null 2>&1; then
  echo "$PORT is in use (rover launch or miniterm still running?). Stop it and try again."
  fuser -v "$PORT" || true
  exit 1
fi
# Use whatever esptool is installed: apt (esptool / esptool.py) or pip (python3 -m esptool).
find_esptool() {
  for c in esptool esptool.py; do
    if command -v "$c" >/dev/null; then ESPTOOL=("$c"); return 0; fi
  done
  if python3 -c "import esptool" 2>/dev/null; then ESPTOOL=(python3 -m esptool); return 0; fi
  return 1
}
if ! find_esptool; then
  echo "esptool not found. Install it once with:  sudo apt install esptool"
  exit 1
fi

ADDR=0x10000
case "$BIN" in *factory.bin) ADDR=0x0 ;; esac
echo "Flashing $BIN ($(stat -c %s "$BIN") bytes, built $(date -r "$BIN" '+%Y-%m-%d %H:%M')) to $PORT at $ADDR"
"${ESPTOOL[@]}" --chip esp32 --port "$PORT" --baud 460800 write_flash "$ADDR" "$BIN"

echo
echo "Checking the new firmware..."
python3 - "$PORT" <<'PY'
import sys, time, serial
s = serial.Serial(sys.argv[1], 115200, timeout=0.2)
time.sleep(2.5)                    # opening the port may reset the board; let it boot
s.reset_input_buffer()
time.sleep(1.0)                    # llc 0.4.0: give the IMU time to start
for cmd in (b"T 0\n", b"I\n", b"B\n", b"C\n", b"Q\n"):
    s.write(cmd); time.sleep(0.3)
seen = set()
end = time.time() + 2
while time.time() < end:
    line = s.readline().decode(errors="replace").strip()
    if line[:2] in ("I,", "A,", "E,") and line not in seen:
        seen.add(line); print("  " + line)
s.write(b"T 20\n")                 # telemetry back on, so the ROS driver starts normally
s.close()
if not any(l.startswith("I,") for l in seen):
    print("  No I line seen. Try: miniterm %s 115200, then T 0 and I" % sys.argv[1])
PY
echo "Done. Telemetry is back on (T 20); you can start the rover launch."
