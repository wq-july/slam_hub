#!/usr/bin/env bash
set -eo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)

if [[ ! -f "$project_root/build/install/setup.bash" ||
      ! -x "$project_root/build/install/lib/msfslam/msf_node" ]]; then
  echo "[ERROR] 请先编译：bash $project_root/scripts/build.sh" >&2
  exit 1
fi

echo "[START] 正在启动定位节点；看到 [READY] 表示订阅已创建，[RX] 表示首次收到对应消息。"
source "$project_root/scripts/env.sh"
exec ros2 launch "$project_root/launch/msf_slam.launch.py" \
  config_path:="$project_root/config/localization.yaml" use_sim_time:=true "$@"
