#!/usr/bin/env bash
# Remove stale Fast DDS shared-memory segments.
#
# Jazzy's default RMW is rmw_fastrtps_cpp, whose SHM transport backs every
# participant with files in /dev/shm (fastrtps_port<N> plus matching
# semaphores). A process killed with SIGKILL - which is what `pkill -9` on a
# wedged simulation does - never releases its ports, so the segment is left
# marked as owned by a PID that no longer exists.
#
# A later participant that opens such a port takes Fast DDS's recovery path,
# and under load that path can block for good: the node's process starts, its
# DDS threads appear, but the main thread never reaches the executor. Observed
# on 2026-09-09 with 317 stale segments present - waypoint_follower, and later
# lifecycle_manager, each came up with ZERO fastrtps segments mapped (a healthy
# node maps 40+) and sat in nanosleep forever. Because nav2's lifecycle manager
# waits on each node in turn, one such casualty leaves the ENTIRE stack
# unactivated: no planner, no controller, no costmaps.
#
# Run this with the stack DOWN, before relaunching.
set -u

# Matching only /proc/<pid>/exe is NOT enough, though it is the obvious thing
# to do. For a Python node - and most of this stack is Python - exe points at
# /usr/bin/python3, so an exe-only matcher sees no live participant for
# controller.py, odom.py, pc2_to_livox.py or cloud_downsample.py and happily
# deletes segments out from under them. It also misses the gz server, which is
# not /usr/bin/gz but a binary the ruby wrapper execs.
#
# So check the command line too. The reason exe was used at all is that a
# command line merely MENTIONING ros2 - this script's own caller, for one - is
# not a participant; that is handled by excluding $$ and $PPID explicitly and
# by skipping our own name.
self_tree=" $$ $PPID "
live=0
for p in $(ls /proc | grep '^[0-9]*$'); do
    case "$self_tree" in *" $p "*) continue ;; esac
    { cmd=$(tr '\0' ' ' < "/proc/$p/cmdline"); } 2>/dev/null || continue
    [ -z "$cmd" ] && continue                     # kernel thread
    case "$cmd" in *clean_dds_shm.sh*) continue ;; esac
    exe=$(readlink /proc/$p/exe 2>/dev/null) || true
    hit=0
    case "$exe" in
        *"_ws/install/"*|*"/opt/ros/jazzy/lib/"*|*"/rviz2") hit=1 ;;
    esac
    case "$cmd" in
        *"_ws/install/"*|*"gz sim"*|*"gz-sim"*|*"/opt/ros/jazzy/lib/"*|\
        *parameter_bridge*|*fastlio_mapping*|*fastdem_node*|*rviz2*) hit=1 ;;
    esac
    [ "$hit" = "1" ] || continue
    live=$((live + 1))
done
if [ "$live" -gt 0 ]; then
    echo "REFUSING: $live ROS/Gazebo process(es) still running." >&2
    echo "Stop the stack first - deleting segments under a live participant" >&2
    echo "corrupts it." >&2
    exit 1
fi

n=$(ls /dev/shm 2>/dev/null | grep -c '^\(sem\.\)\?fastrtps' || true)
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
echo "removed $n stale Fast DDS segment(s); $(ls /dev/shm | wc -l) entries left in /dev/shm"
