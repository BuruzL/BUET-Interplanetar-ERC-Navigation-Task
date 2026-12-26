#!/usr/bin/env python3
"""Terrain-aware frontier exploration.

A frontier is a traversable cell that touches unknown space. Exploring means
repeatedly driving to the most promising frontier until none are left.

What makes this terrain-aware: the candidates are scored using the cost that
rover_terrain_layer has already written into the global costmap, so a frontier
sitting behind a slope the rover cannot climb is ranked below an equally large
one on flat ground. A costmap-agnostic explorer would treat them alike.

Design notes that matter in practice:

* Goals are sent in the costmap's own frame (odom here). No map frame is
  assumed, so this works with FAST-LIO supplying the pose and no SLAM map.
* Hysteresis: the current goal is kept until it is reached, fails, or a
  candidate appears that is meaningfully better. Without this the rover
  oscillates between two similar frontiers and makes no progress.
* Blacklisting: a frontier whose goal is aborted, or which the rover fails to
  approach, is suppressed within a radius so the same dead end is not retried
  forever.
* Stopping (Ctrl+C / SIGINT, e.g. the GUI's Stop exploring) cancels the active
  Nav2 goal BEFORE the node exits, so the rover does not keep driving to the
  last frontier after exploration was stopped.
* ~/status (std_msgs/String, JSON, latched) reports the state for the GUI:
  waiting | exploring | complete | stopped, plus frontier count and goal.
"""
import json
import math
import signal

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

import tf2_ros
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

try:
    from scipy import ndimage
except ImportError:  # pragma: no cover
    ndimage = None

UNKNOWN = -1


class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')

        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('base_frame', 'base_footprint')
        # Cells at or above this cost are treated as untraversable, so they are
        # neither frontier candidates nor approach targets. 99 keeps the
        # inflation gradient usable while excluding lethal and inscribed cells.
        self.declare_parameter('max_traversable_cost', 90)
        # Frontier clusters smaller than this are sensor noise at the map edge.
        self.declare_parameter('min_frontier_cells', 12)
        # Scoring weights. Distance is in metres, size in cells, cost in the
        # costmap's 0-100 scale.
        self.declare_parameter('w_distance', 1.0)
        self.declare_parameter('w_size', 0.35)
        self.declare_parameter('w_cost', 0.05)
        # Do not bother with frontiers closer than this: the rover is already
        # effectively there and the goal would complete instantly.
        self.declare_parameter('min_goal_distance', 1.0)
        self.declare_parameter('blacklist_radius', 1.5)
        self.declare_parameter('planning_period', 3.0)
        # A new candidate must beat the active one by this fraction before the
        # goal is switched. Pure hysteresis; prevents dithering.
        self.declare_parameter('switch_margin', 0.25)
        self.declare_parameter('publish_markers', True)

        g = self.get_parameter
        self.max_cost = int(g('max_traversable_cost').value)
        self.min_cells = int(g('min_frontier_cells').value)
        self.w_d = float(g('w_distance').value)
        self.w_s = float(g('w_size').value)
        self.w_c = float(g('w_cost').value)
        self.min_goal_d = float(g('min_goal_distance').value)
        self.bl_radius = float(g('blacklist_radius').value)
        self.switch_margin = float(g('switch_margin').value)
        self.base_frame = g('base_frame').value

        self.grid = None
        self.blacklist = []          # [(x, y)] in costmap frame
        self.active_goal = None      # (x, y)
        self.active_score = None
        self.goal_handle = None
        self.goal_busy = False
        self.done = False
        # Monotonic token identifying the goal currently owned by this node.
        # A cancelled goal still delivers a result callback afterwards; without
        # this token that stale callback blacklists whichever frontier has
        # since become active and clears goal_busy for a goal that is still
        # running, which made the explorer thrash through its candidates.
        self.goal_seq = 0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Costmaps are latched: match durability or nothing is ever received.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, g('costmap_topic').value,
                                 self._on_costmap, qos)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # TRANSIENT_LOCAL: RViz subscribes to marker topics with transient-local
        # durability, and a volatile publisher is incompatible -- RViz logged
        # "requesting incompatible QoS ... No messages will be sent to it" and
        # showed nothing. Latching also means a newly-opened RViz immediately
        # sees the current frontiers instead of waiting for the next cycle.
        marker_qos = QoSProfile(depth=1,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE,
                                history=HistoryPolicy.KEEP_LAST)
        self.markers = (self.create_publisher(MarkerArray, '~/frontiers', marker_qos)
                        if bool(g('publish_markers').value) else None)

        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE,
                                history=HistoryPolicy.KEEP_LAST)
        self.status_pub = self.create_publisher(String, '~/status', status_qos)
        self.reached = 0
        self.n_frontiers = 0
        self.state = 'waiting'
        self.reason = 'waiting for the global costmap'
        self._publish_status()

        self.create_timer(float(g('planning_period').value), self._tick)

        if ndimage is None:
            self.get_logger().error(
                'scipy is required for frontier clustering (apt install python3-scipy)')
        self.get_logger().info(
            f"frontier_explorer: {g('costmap_topic').value}, "
            f"traversable<{self.max_cost}, min cluster {self.min_cells} cells")

    # ---------------------------------------------------------------- inputs

    def _on_costmap(self, msg):
        self.grid = msg

    def _robot_xy(self, frame):
        try:
            t = self.tf_buffer.lookup_transform(frame, self.base_frame,
                                                rclpy.time.Time())
            return np.array([t.transform.translation.x,
                             t.transform.translation.y])
        except tf2_ros.TransformException:
            return None

    # ------------------------------------------------------------- frontiers

    def _find_frontiers(self, msg, robot):
        """Return [(centroid_xy, approach_xy, n_cells, mean_cost)] descending by score."""
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        a = np.asarray(msg.data, dtype=np.int16).reshape(h, w)

        unknown = a == UNKNOWN
        free = (a >= 0) & (a < self.max_cost)

        # A frontier cell is free and 4-adjacent to unknown. Dilating the
        # unknown mask and intersecting with free does this in one pass.
        nbr = ndimage.binary_dilation(
            unknown, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool))
        frontier = free & nbr
        if not frontier.any():
            return []

        labels, n = ndimage.label(
            frontier, structure=np.ones((3, 3), bool))   # 8-connected clusters
        out = []
        for idx in range(1, n + 1):
            sel = labels == idx
            count = int(sel.sum())
            if count < self.min_cells:
                continue
            jj, ii = np.nonzero(sel)
            xs = ox + (ii + 0.5) * res
            ys = oy + (jj + 0.5) * res
            centroid = np.array([xs.mean(), ys.mean()])
            costs = a[jj, ii]

            # Approach the cheapest cell of the cluster rather than the
            # centroid: the centroid of a curved frontier can land in unknown
            # or lethal space, which Nav2 would reject.
            best = int(np.argmin(costs))
            approach = np.array([xs[best], ys[best]])

            d = float(np.linalg.norm(approach - robot))
            if d < self.min_goal_d:
                continue
            if self._blacklisted(approach):
                continue
            out.append((centroid, approach, count, float(costs.mean()), d))

        out.sort(key=self._score)
        return out

    def _score(self, f):
        """Lower is better: near, large and cheap wins."""
        _, _, count, mean_cost, d = f
        return self.w_d * d - self.w_s * math.sqrt(count) + self.w_c * mean_cost

    def _blacklisted(self, xy):
        return any(np.linalg.norm(xy - np.asarray(b)) < self.bl_radius
                   for b in self.blacklist)

    # ------------------------------------------------------------------ goals

    def _publish_status(self):
        msg = {'state': self.state, 'reason': self.reason,
               'frontiers': self.n_frontiers, 'goal': self.active_goal,
               'reached': self.reached, 'blacklisted': len(self.blacklist)}
        self.status_pub.publish(String(data=json.dumps(msg)))

    def _set_state(self, state, reason=''):
        self.state, self.reason = state, reason
        self._publish_status()

    def _tick(self):
        if self.done:
            return
        if self.grid is None or ndimage is None:
            self._set_state('waiting', 'waiting for the global costmap'
                            if ndimage is not None else 'scipy missing')
            return
        frame = self.grid.header.frame_id
        robot = self._robot_xy(frame)
        if robot is None:
            self.get_logger().warn(f'no TF {frame} -> {self.base_frame} yet',
                                   throttle_duration_sec=10.0)
            self._set_state('waiting', f'no TF {frame} -> {self.base_frame}')
            return
        if not self.nav.server_is_ready():
            self.get_logger().warn('waiting for navigate_to_pose action server',
                                   throttle_duration_sec=10.0)
            self._set_state('waiting', 'waiting for Nav2 (navigate_to_pose)')
            return

        frontiers = self._find_frontiers(self.grid, robot)
        self.n_frontiers = len(frontiers)
        self._publish_markers(frontiers, frame)

        if not frontiers:
            if not self.goal_busy:
                self.get_logger().info(
                    'no reachable frontiers remain - exploration complete')
                self.done = True
                self._set_state('complete', 'no reachable frontiers remain')
            return
        self._set_state('exploring', f'{len(frontiers)} frontier(s)')

        best = frontiers[0]
        best_score = self._score(best)

        if self.goal_busy:
            # Only switch for a clearly better candidate (hysteresis).
            if self.active_score is None:
                return
            improvement = (self.active_score - best_score) / max(
                abs(self.active_score), 1e-6)
            if improvement < self.switch_margin:
                return
            far_enough = (self.active_goal is None or
                          np.linalg.norm(best[1] - np.asarray(self.active_goal))
                          > self.bl_radius)
            if not far_enough:
                return
            self.get_logger().info(
                f'switching frontier: score {self.active_score:.2f} -> '
                f'{best_score:.2f}')
            self._cancel()

        self._send(best, frame, best_score)

    def _send(self, f, frame, score):
        _, approach, count, mean_cost, d = f
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(approach[0])
        p.pose.position.y = float(approach[1])
        # Face the frontier, so the lidar sweeps the unknown region on arrival.
        robot = self._robot_xy(frame)
        yaw = math.atan2(approach[1] - robot[1], approach[0] - robot[0]) \
            if robot is not None else 0.0
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        goal.pose = p

        self.goal_seq += 1
        seq = self.goal_seq
        self.active_goal = (float(approach[0]), float(approach[1]))
        self.active_score = score
        self.goal_busy = True
        self.get_logger().info(
            f'-> frontier ({approach[0]:+.2f}, {approach[1]:+.2f})  '
            f'{count} cells, {d:.1f} m, mean cost {mean_cost:.0f}, score {score:.2f}')
        self.nav.send_goal_async(goal).add_done_callback(
            lambda f, q=seq: self._on_accepted(f, q))

    def _on_accepted(self, fut, seq):
        if seq != self.goal_seq:
            return                      # superseded before acceptance
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().warn('goal rejected - blacklisting frontier')
            self._retire(blacklist=True)
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(
            lambda f, q=seq: self._on_result(f, q))

    def _on_result(self, fut, seq):
        if seq != self.goal_seq:
            # Result of a goal we already cancelled. Ignore it: acting on it
            # would retire the goal that replaced it.
            return
        res = fut.result()
        status = getattr(res, 'status', None)
        # action_msgs/GoalStatus: 4 SUCCEEDED, 5 CANCELED, 6 ABORTED
        if status == 4:
            self.get_logger().info('frontier reached')
            self.reached += 1
            # Blacklist anyway: the region is now mapped, so this exact
            # frontier should not be re-selected while the map catches up.
            self._retire(blacklist=True)
        elif status == 5:
            self.get_logger().info('goal canceled')
            self._retire(blacklist=False)
        else:
            self.get_logger().warn(
                f'goal aborted (status {status}) - blacklisting frontier')
            self._retire(blacklist=True)

    def _retire(self, blacklist):
        if blacklist and self.active_goal is not None:
            self.blacklist.append(self.active_goal)
        self.active_goal = None
        self.active_score = None
        self.goal_handle = None
        self.goal_busy = False

    def _cancel(self):
        # Bump the token first so any in-flight callbacks for this goal are
        # recognised as stale.
        self.goal_seq += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self._retire(blacklist=False)

    # --------------------------------------------------------------- markers

    def _publish_markers(self, frontiers, frame):
        if self.markers is None:
            return
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, (centroid, approach, count, mean_cost, d) in enumerate(frontiers[:20]):
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'frontiers'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = Point(x=float(approach[0]), y=float(approach[1]), z=0.2)
            m.pose.orientation.w = 1.0
            s = 0.2 + 0.02 * math.sqrt(count)
            m.scale.x = m.scale.y = m.scale.z = s
            # Best candidate green, the rest fading to red by rank.
            t = i / max(len(frontiers) - 1, 1)
            m.color = ColorRGBA(r=float(t), g=float(1.0 - t), b=0.1, a=0.85)
            arr.markers.append(m)
        self.markers.publish(arr)


def main(args=None):
    # Handle SIGINT/SIGTERM ourselves: rclpy's default handler shuts the
    # context down immediately, and then the goal cancel below could never be
    # sent -- Nav2 would keep driving to the last frontier.
    rclpy.init(args=args, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = FrontierExplorer()
    stop = {'now': False}

    def on_signal(signum, frame):
        stop['now'] = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    while rclpy.ok() and not stop['now']:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.get_logger().info('stopping exploration - cancelling the active goal')
    node.done = True
    node._cancel()
    node._set_state('stopped', 'stopped by operator')
    end = node.get_clock().now().nanoseconds + 700_000_000
    while node.get_clock().now().nanoseconds < end:     # let the cancel go out
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
