#!/usr/bin/env bash
# Stop every process belonging to the rover stack.
#
# WHY THIS IS NOT A ONE-LINE pkill
# --------------------------------
# Two traps, both of which have bitten this project:
#
# 1. /proc/<pid>/exe IS NOT ENOUGH. For a Python node - and most of this stack
#    is Python - the exe symlink points at /usr/bin/python3, not at anything
#    under the workspace. A matcher keyed on exe therefore misses controller.py,
#    odom.py, pc2_to_livox.py, cloud_downsample.py and cube_detector.py
#    entirely. Observed: THREE overlapping stacks left running after what
#    looked like a successful "kill all", the oldest 111 minutes old, with two
#    gz servers fighting over the same world. So match the full command line
#    for the workspace path as well.
#
# 2. gz DOES NOT LIVE UNDER /usr/bin/gz. `gz sim` is a ruby launcher that
#    execs a server binary elsewhere, so patterns like */gz or */ruby catch
#    the wrapper and leave the simulation itself running - which is worse than
#    useless, because the surviving server keeps publishing the OLD world's
#    ground truth and the next run silently measures the wrong robot.
#
# pkill's usual [b]racket self-exclusion trick is also unreliable here: the
# words we match on appear in this script's own command line. Explicit PID
# comparison against $$ and $PPID is the only thing that holds.
set -u

PAT='_ws/install/|ws_livox/install/|ws_zed/install/|livox_ros_driver2_node|component_container_isolated|ros2 launch|gz sim|gz-sim|ign gazebo|parameter_bridge|robot_state_publisher|/opt/ros/jazzy/lib/|rviz2|fastlio_mapping|fastdem_node|grid_map_visualization|twist_mux|controller_manager|ekf_node|ekf_filter'

collect() {
    for p in $(ls /proc 2>/dev/null | grep '^[0-9]*$'); do
        [ "$p" = "$$" ] && continue
        [ "$p" = "$PPID" ] && continue
        # The shell reports a failed redirection itself, so 2>/dev/null on tr
        # is not enough - a PID that exits between ls and here would print
        # "No such file or directory". Group-redirect the whole assignment.
        { cmd=$(tr '\0' ' ' < "/proc/$p/cmdline"); } 2>/dev/null || continue
        [ -z "$cmd" ] && continue                    # kernel thread
        case "$cmd" in *kill_stack.sh*) continue ;; esac
        printf '%s\n' "$cmd" | grep -qE "$PAT" && echo "$p"
    done
}

n=$(collect | wc -l)
echo "stopping $n process(es)"
for p in $(collect); do kill -TERM "$p" 2>/dev/null; done
python3 -c 'import time; time.sleep(5)' 2>/dev/null || true
for p in $(collect); do kill -KILL "$p" 2>/dev/null; done
python3 -c 'import time; time.sleep(2)' 2>/dev/null || true

left=$(collect | wc -l)
if [ "$left" -gt 0 ]; then
    echo "WARNING: $left survivor(s):" >&2
    for p in $(collect); do
        echo "  $p  $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-110)" >&2
    done
    exit 1
fi
echo "all stopped"
