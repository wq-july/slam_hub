#!/usr/bin/env bash
set -euo pipefail
source /etc/os-release
if [[ ${ID} != ubuntu || ${VERSION_ID} != 24.04 ]]; then
  echo 'This script supports Ubuntu 24.04 (ROS 2 Jazzy) only.' >&2
  exit 1
fi
sudo apt-get update
sudo apt-get install -y ca-certificates curl python3 software-properties-common
sudo add-apt-repository -y universe
if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
  task_tmp=$(mktemp -d)
  trap 'rm -rf "$task_tmp"' EXIT
  curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest -o "$task_tmp/release.json"
  version=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["tag_name"])' "$task_tmp/release.json")
  curl -fL "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb" -o "$task_tmp/ros2-apt-source.deb"
  sudo dpkg -i "$task_tmp/ros2-apt-source.deb"
fi
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake ninja-build pkg-config \
  libeigen3-dev libgoogle-glog-dev libyaml-cpp-dev libopencv-dev libpcl-dev libceres-dev \
  clangd clang-format \
  ros-jazzy-ros-base \
  ros-jazzy-nav-msgs ros-jazzy-sensor-msgs ros-jazzy-rosidl-default-generators \
  python3-colcon-common-extensions
echo 'Dependencies installed. Next: bash scripts/build.sh'
