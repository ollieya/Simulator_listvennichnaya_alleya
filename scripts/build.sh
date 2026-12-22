#!/usr/bin/env bash
set -euo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
workspace=${SIMULATOR_WS:-"$HOME/listvennichnaya_ws"}
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo 'ROS Noetic не найден. Установите зависимости по README.md.' >&2
  exit 1
fi
mkdir -p "$workspace/src"
source_link="$workspace/src/listvennichnaya_project"
if [[ -e "$source_link" || -L "$source_link" ]]; then
  [[ $(readlink -f "$source_link") == "$repo/src" ]] || {
    echo "Другая копия проекта уже находится в $source_link. Задайте SIMULATOR_WS." >&2
    exit 1
  }
else
  ln -s "$repo/src" "$source_link"
fi
set +u
source /opt/ros/noetic/setup.bash
set -u
catkin_make -C "$workspace" -DCMAKE_BUILD_TYPE=Release -j"${SIMULATOR_JOBS:-2}" install
