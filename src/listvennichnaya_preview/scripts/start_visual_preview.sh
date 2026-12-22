#!/usr/bin/env bash
set -eo pipefail
workspace=${SIMULATOR_WS:-"$HOME/listvennichnaya_ws"}
source "$workspace/install/setup.bash"
export GAZEBO_MODEL_PATH="$(rospack find listvennichnaya_preview)/models:$(rospack find listvennichnaya_scene)/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="$workspace/install/lib:/opt/ros/noetic/lib:/usr/lib/x86_64-linux-gnu/gazebo-11/plugins${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
python3 "$(rospack find listvennichnaya_preview)/scripts/preview_session.py" "${1:-alley}" "${2:-clean}" "${3:-standard}" --training
