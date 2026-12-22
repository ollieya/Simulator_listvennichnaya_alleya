#!/usr/bin/env bash
# Use: source scripts/env.sh
workspace=${SIMULATOR_WS:-"$HOME/listvennichnaya_ws"}
if [[ ! -f "$workspace/install/setup.bash" ]]; then
  echo "Сначала выполните bash scripts/build.sh (с тем же SIMULATOR_WS)." >&2
  return 1
fi
source /opt/ros/noetic/setup.bash
source "$workspace/install/setup.bash"
export GAZEBO_MODEL_PATH="$(rospack find listvennichnaya_preview)/models:$(rospack find listvennichnaya_scene)/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="$workspace/install/lib:/opt/ros/noetic/lib:/usr/lib/x86_64-linux-gnu/gazebo-11/plugins${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_DATABASE_URI=
export GAZEBO_IP=127.0.0.1
