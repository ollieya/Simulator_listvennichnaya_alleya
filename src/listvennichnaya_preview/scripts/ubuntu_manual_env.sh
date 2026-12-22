#!/usr/bin/env bash
# Compatibility helper. Prefer source scripts/env.sh from the repository root.
workspace=${SIMULATOR_WS:-"$HOME/listvennichnaya_ws"}
source /opt/ros/noetic/setup.bash
source "$workspace/install/setup.bash"
export GAZEBO_MODEL_PATH="$(rospack find listvennichnaya_preview)/models:$(rospack find listvennichnaya_scene)/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="$workspace/install/lib:/opt/ros/noetic/lib:/usr/lib/x86_64-linux-gnu/gazebo-11/plugins${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_DATABASE_URI=
export GAZEBO_IP=127.0.0.1
