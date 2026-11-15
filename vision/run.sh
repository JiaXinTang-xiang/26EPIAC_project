#!/usr/bin/env bash
# 复用既有 YOLO 虚拟环境；可通过 VISION_PYTHON 指定其他解释器。
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
vision_python="${VISION_PYTHON:-/home/jiaxintang/yolo-project/.venv/bin/python}"
if [[ ! -x "$vision_python" ]]; then
    echo "找不到 YOLO 环境: $vision_python；请设置 VISION_PYTHON。" >&2
    exit 1
fi
exec "$vision_python" "$script_dir/main.py" "$@"
