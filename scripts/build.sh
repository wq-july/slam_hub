#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# ROS 消息生成使用系统 Python，避免 Conda 环境干扰。
export PATH=/usr/bin:/bin:$PATH
source /opt/ros/jazzy/setup.bash
mkdir -p "$root/build"
touch "$root/build/COLCON_IGNORE"
# 同一构建目录只允许一个构建进程，避免同时生成/覆盖对象文件。
exec 9>"$root/build/.build.lock"
if ! flock -n 9; then
  echo 'Waiting for the previous build to finish...'
  flock 9
fi

# Eigen/Ceres 编译较耗内存：默认最多 8 路，每路预留约 2 GiB。
# 同时尊重容器内存/CPU 配额；BUILD_JOBS 可显式覆盖。
if [[ -z ${BUILD_JOBS:-} ]]; then
  BUILD_JOBS=$(/usr/bin/python3 - <<'PY'
import os
from pathlib import Path
jobs = min(8, len(os.sched_getaffinity(0)))
mem = next(int(line.split()[1])*1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))
limit = Path('/sys/fs/cgroup/memory.max')
if limit.exists() and limit.read_text().strip() != 'max':
    mem = min(mem, int(limit.read_text()))
quota = Path('/sys/fs/cgroup/cpu.max')
if quota.exists():
    amount, period = quota.read_text().split()
    if amount != 'max': jobs = min(jobs, max(1, (int(amount)+int(period)-1)//int(period)))
print(max(1, min(jobs, (mem-2*1024**3)//(2*1024**3))))
PY
  )
fi
if [[ ! $BUILD_JOBS =~ ^[1-9][0-9]*$ ]]; then
  echo 'BUILD_JOBS must be a positive integer' >&2
  exit 2
fi
export CMAKE_BUILD_PARALLEL_LEVEL=$BUILD_JOBS
# colcon 未发现 MAKEFLAGS 时会额外传入 CPU 数量（如 -j28），覆盖上面的限制。
# 提供明确的 make 并行参数，让 colcon 不再追加；Ninja 由 CMake 的环境变量控制。
export MAKEFLAGS="${MAKEFLAGS:+$MAKEFLAGS }-j${BUILD_JOBS} -l${BUILD_JOBS}"
# 新构建目录优先使用 Ninja；已有 Makefiles 目录继续复用，不强制清空。
if [[ ! -f "$root/build/msfslam/CMakeCache.txt" && -z ${CMAKE_GENERATOR:-} ]] && command -v ninja >/dev/null; then
  export CMAKE_GENERATOR=Ninja
fi
if command -v ccache >/dev/null; then
  export CCACHE_BASEDIR="$root"
  export CCACHE_DIR="${CCACHE_DIR:-$root/.cache/ccache}"
fi
echo "Build parallelism: $BUILD_JOBS"
cd "$root"
colcon --log-base "$root/build/log" build \
  --base-paths "$root" --build-base "$root/build" \
  --install-base "$root/build/install" --merge-install \
  --event-handlers console_direct- log- summary+ \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 "$@"
echo 'Build finished. In bash: source scripts/env.sh'
echo 'In zsh: source scripts/env.zsh'
