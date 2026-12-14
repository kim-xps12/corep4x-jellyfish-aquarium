#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build
src=tools/preview.c
out=build/aquarium.mp4
if [ "${1:-}" = battery ]; then
    src=tools/battery_preview.c
    out=build/battery.mp4
fi
if [ "${1:-}" = turn ]; then
    src=tools/turn_preview.c
    out=build/rotation.mp4
fi
cc -std=c11 -O2 -Wall -Wextra -Imain "$src" main/reef.c -lm -o build/preview
build/preview | ffmpeg -loglevel error -y -f rawvideo -pix_fmt rgb565le -s 480x480 -r 60 -i - \
  -c:v libx264 -crf 15 -pix_fmt yuv420p -movflags +faststart "$out"
