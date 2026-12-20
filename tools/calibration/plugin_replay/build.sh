#!/usr/bin/env bash
# Builds harness_twr against the plugin's current source, inside the
# simulator's container (it needs the container's Gazebo libraries).
#
# Usage, from the host:
#   bash tools/calibration/plugin_replay/build.sh [container]   (default: uwbpx4sim)
# The binary goes to tools/calibration/plugin_replay/build/harness_twr.
set -euo pipefail

CONTAINER="${1:-uwbpx4sim}"
# The repo as the container mounts it (docker/docker-compose.yml).
REPO=/home/jazzy/ros2_ws/src/UWBPX4Sim
DIR="$REPO/tools/calibration/plugin_replay"
PKGS="gz-sim8 gz-transport13 gz-plugin2 sdformat14 gz-common5-graphics"

# The host user can't enter the container user's home, where the repo is
# mounted, so build as root and then give build/ to the host user.
docker exec -u 0 -e HOME=/tmp "$CONTAINER" bash -lc "
  set -e
  mkdir -p '$DIR/build'
  g++ -O2 -std=c++17 -Wall -Wextra -Wfloat-equal -Werror -I'$REPO/uwb_gazebo_plugin' \$(pkg-config --cflags $PKGS) \
    '$DIR/harness_twr.cpp' '$REPO/uwb_gazebo_plugin/UWBGazeboSystem.cpp' \
    -o '$DIR/build/harness_twr' \$(pkg-config --libs $PKGS)
  chown -R $(id -u):$(id -g) '$DIR/build'
"
echo "Built $DIR/build/harness_twr (in $CONTAINER)"
