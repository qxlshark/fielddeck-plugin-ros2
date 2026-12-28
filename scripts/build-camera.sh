#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
default_runtime="$HOME/fielddeck-runtime"
legacy_runtime="$HOME/robot-console-runtime"
if [[ -d "$default_runtime" || ! -d "$legacy_runtime" ]]; then
    runtime="$default_runtime"
else
    runtime="$legacy_runtime"
fi
out=${1:-"$runtime/native/libfielddeck_camera.so"}
mkdir -p "$(dirname -- "$out")"
tmp=$(mktemp "$(dirname -- "$out")/camera-XXXXXX.so")
trap 'rm -f "$tmp"' EXIT
g++ -std=c++17 -O3 -Wall -Wextra -fPIC -shared "$root/native/egl_camera.cpp" \
    -o "$tmp" $(pkg-config --cflags --libs egl glesv2 gstreamer-app-1.0)
chmod 755 "$tmp"
mv -f "$tmp" "$out"
printf '%s\n' "$out"
