#!/bin/zsh
set -e
cd "${0:A:h}"
export IDF_PATH="${IDF_PATH:-$HOME/esp/esp-idf-v5.5.6}"
source "$IDF_PATH/export.sh"
export IDF_COMPONENT_MANAGER=0
port=${1:-${ESPPORT:-}}
if [[ -z "$port" && -s .local/serial ]]; then
    port=$(python - <<'PY'
from pathlib import Path
from serial.tools.list_ports import comports
target = Path(".local/serial").read_text().strip()
ports = [p.device for p in comports() if p.serial_number == target and p.device.startswith('/dev/cu.')]
if len(ports) != 1:
    raise SystemExit("対象の CoreP4X を特定できません。USB 接続を確認してください。")
print(ports[0])
PY
)
fi
if [[ -z "$port" ]]; then
    python -m serial.tools.list_ports
    echo 'CoreP4X のポートを指定してください。例  ./flash.command /dev/cu.usbmodem101'
    exit 1
fi
echo "CoreP4X ($port) に水族館を書き込みます"
idf.py -DFAST_DRAW_DEMO=OFF -p "$port" build flash
