#!/usr/bin/env bash
# Build this workspace.
#
#   tools/build.sh            laptop / desktop: everything, including Gazebo (rover_simulation)
#   tools/build.sh jetson     the rover: everything EXCEPT the Gazebo simulation
#   tools/build.sh <profile> --packages-select arch_missions    extra colcon arguments pass through
#
# Sources ROS 2 Jazzy and, when present, the sensor-driver workspaces the stack
# needs at build time (~/ws_livox: livox_ros_driver2 messages for FAST-LIO,
# ~/ws_zed: zed-ros2-wrapper). Their order is recorded in install/setup.bash,
# so ALWAYS build through this script: a build without ~/ws_livox sourced
# leaves FAST-LIO unable to find its Livox message library at run time.
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROFILE="${1:-full}"
[ $# -gt 0 ] && shift

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
for overlay in "$HOME/ws_livox/install/setup.bash" "$HOME/ws_zed/install/setup.bash"; do
    # shellcheck disable=SC1090
    [ -f "$overlay" ] && source "$overlay" && echo "sourced $overlay"
done

case "$PROFILE" in
    full|sim|laptop) SKIP=() ;;
    jetson|real|rover) SKIP=(--packages-skip rover_simulation) ;;
    *) echo "unknown profile '$PROFILE' (use: full | jetson)"; exit 2 ;;
esac

cd "$WS"
echo "building profile '$PROFILE' in $WS"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release "${SKIP[@]}" "$@"
echo
echo "done. In every new terminal:  source $WS/install/setup.bash"
