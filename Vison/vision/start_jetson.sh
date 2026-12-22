#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
vision_python="${VISION_PYTHON:-/usr/bin/python3}"
arm_port="${ARM_PORT:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}"
ring_weights="${RING_WEIGHTS:-$repo_dir/Vison/best_ring.engine}"

cd -- "$repo_dir"
if [[ ! -f "$ring_weights" ]]; then
    printf '找不到编号靶模型 %s。可通过 RING_WEIGHTS 指定模型。\n' "$ring_weights" >&2
    exit 1
fi

# Jetson 先启动，再在串口屏选择路线。
exec "$vision_python" -u -m Vison.vision.main --arm-link --course --headless \
    --serial-port "$arm_port" --serial-coordinate-space undistorted_image_px \
    --material-hsv "$repo_dir/Vison/vision/material_hsv_default.json" \
    --ring-weights "$ring_weights" "$@"
