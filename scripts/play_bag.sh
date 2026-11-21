#!/usr/bin/env bash
set -eo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
bag_path="$project_root/../datasets/NavINST_Urban01_ros2"

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  echo "用法：$0 [ROS2包目录] [ros2 bag play 参数...]"
  echo "默认数据：$bag_path"
  echo "示例：$0 --rate 2.0"
  exit 0
fi
if [[ $# -gt 0 && "$1" != -* ]]; then
  bag_path=$1
  shift
fi
if [[ ! -r "$bag_path/metadata.yaml" ]]; then
  echo "[ERROR] 未找到 ROS2 包元数据：$bag_path/metadata.yaml" >&2
  exit 1
fi

echo "[PLAY] 正在打开 $bag_path"
echo "[PLAY] 默认 1 倍速，打开后预留 3 秒用于 DDS 连接；用 --rate 2.0 加速。节点终端每 5 秒显示收数与处理进度。"
source "$project_root/scripts/env.sh"
exec ros2 bag play "$bag_path" --clock --delay 3 "$@"
