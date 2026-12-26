#!/usr/bin/env python3
"""aruco_follower -- track an ArUco marker, and (when enabled) follow it with Nav2.

Input:  source:=aruco_opencv  /aruco_detections (aruco_opencv_msgs, poses in the
                               camera frame) - the real rover's detector
        source:=apriltag_ros  /aruco/apriltag_detections (apriltag_msgs) + the tag
                               poses apriltag_node puts into TF (frame
                               tag_frame_format, e.g. aruco_tag_4) - the
                               simulation fallback when aruco_opencv is not
                               installed (aruco.launch.py detector:=auto)
Output: /aruco/target_pose   the tracked marker, in `global_frame` (map) - always
        /aruco/follow_goal   the goal sent to Nav2 while following
        ~/status             JSON: state, marker id, distance, age

Following is OFF at start. Switch it with the service:
    ros2 service call /aruco_follower/enable std_srvs/srv/SetBool "{data: true}"
While on, it sends NavigateToPose goals that leave a `follow_distance` GAP between
the rover's FRONT (front_offset ahead of base_footprint) and the marker,
facing it, re-sent when the marker moves more than `regoal_distance`. Nav2 does
the driving (costmaps, obstacle avoidance, the GUI's Enable and E-STOP all
apply). Marker lost for `lost_timeout` s -> the goal is cancelled and the rover
stops. Close enough already -> no new goal (it does not creep onto the marker).

All timing (lost_timeout, regoal_period) runs on the NODE clock, i.e. sim time
in Gazebo: at a real-time factor well below 1 a wall-clock timeout fired between
two camera frames and the target was "lost" all the time.
"""
import json
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped transforms)
import tf2_ros


class ArucoFollower(Node):
    def __init__(self):
        super().__init__("aruco_follower")
        p = self.declare_parameter
        self.marker_id = int(p("marker_id", -1).value)          # -1: the nearest one
        self.frame = p("global_frame", "map").value
        self.base = p("base_frame", "base_footprint").value
        # GAP between the rover's front and the tag. The goal is for base_footprint,
        # so the centre stops front_offset further back (footprint half-length).
        self.gap = float(p("follow_distance", 0.4).value)        # [m] front -> tag
        self.front = float(p("front_offset", 0.53).value)        # [m] centre -> front
        self.dist = self.gap + self.front                        # centre -> tag
        self.regoal = float(p("regoal_distance", 0.3).value)     # [m] re-send if it moved this much
        self.period = float(p("regoal_period", 1.0).value)       # [s] at most one goal per period
        self.lost = float(p("lost_timeout", 2.0).value)          # [s] then cancel
        self.enabled = bool(p("enabled", False).value)
        self.source = p("source", "aruco_opencv").value          # or apriltag_ros
        self.tag_frame_format = p("tag_frame_format", "aruco_tag_{id}").value

        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self, spin_thread=True)   # lookups block in callbacks
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.pub_target = self.create_publisher(PoseStamped, "/aruco/target_pose", 5)
        self.pub_goal = self.create_publisher(PoseStamped, "/aruco/follow_goal", 5)
        self.pub_status = self.create_publisher(String, "~/status", 5)
        if self.source == "apriltag_ros":
            from apriltag_msgs.msg import AprilTagDetectionArray
            self.create_subscription(
                AprilTagDetectionArray,
                p("detections_topic", "/aruco/apriltag_detections").value,
                self.on_apriltag, 5)
        else:
            from aruco_opencv_msgs.msg import ArucoDetection
            self.create_subscription(
                ArucoDetection, p("detections_topic", "/aruco_detections").value,
                self.on_detection, 5)
        self.create_service(SetBool, "~/enable", self.on_enable)
        self.create_timer(0.2, self.tick)
        self.add_on_set_parameters_callback(self.on_params)   # live: ros2 param set

        self.target = None          # PoseStamped in self.frame
        self.target_id = None
        self.seen_t = 0.0           # node-clock seconds
        self.goal_handle = None
        self.last_goal = None       # (x, y)
        self.last_goal_t = 0.0
        self.state = "idle"
        self.get_logger().info(
            f"[{self.source}] tracking marker "
            f"{'nearest' if self.marker_id < 0 else self.marker_id} in "
            f"{self.frame}; following {'ON' if self.enabled else 'OFF'} (service ~/enable), "
            f"stopping with a {self.gap:.2f} m gap between the rover's front and the tag")

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == "follow_distance":
                self.gap = float(prm.value)
                self.dist = self.gap + self.front
            elif prm.name == "front_offset":
                self.front = float(prm.value)
                self.dist = self.gap + self.front
            elif prm.name == "marker_id":
                self.marker_id = int(prm.value)
            elif prm.name == "regoal_distance":
                self.regoal = float(prm.value)
            elif prm.name == "lost_timeout":
                self.lost = float(prm.value)
            self.get_logger().info(f"{prm.name} -> {prm.value}")
        self.last_goal = None                     # re-plan with the new setting
        return SetParametersResult(successful=True)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------- tracking
    def on_apriltag(self, msg):
        """apriltag_ros: ids in the message, poses in TF (camera -> tag frame)."""
        ids = [d.id for d in msg.detections if self.marker_id < 0 or d.id == self.marker_id]
        best = None
        for tid in ids:
            try:
                t = self.tf.lookup_transform(self.frame, self.tag_frame_format.format(id=tid),
                                             rclpy.time.Time.from_msg(msg.header.stamp),
                                             timeout=Duration(seconds=0.1))
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f"tag {tid} -> {self.frame} transform failed: {e}",
                                       throttle_duration_sec=5.0)
                continue
            ps = PoseStamped()
            ps.header = t.header
            ps.pose.position.x = t.transform.translation.x
            ps.pose.position.y = t.transform.translation.y
            ps.pose.position.z = t.transform.translation.z
            ps.pose.orientation = t.transform.rotation
            robot = self.robot_xy()
            d = 0.0 if robot is None else math.hypot(ps.pose.position.x - robot[0],
                                                     ps.pose.position.y - robot[1])
            if best is None or d < best[0]:
                best = (d, tid, ps)
        if best is not None:
            self.target, self.target_id, self.seen_t = best[2], best[1], self.now_s()
            self.pub_target.publish(best[2])

    def on_detection(self, msg):
        if not msg.markers:
            return
        cands = [m for m in msg.markers if self.marker_id < 0 or m.marker_id == self.marker_id]
        if not cands:
            return
        m = min(cands, key=lambda k: k.pose.position.z)          # nearest along the optical axis
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = m.pose
        try:
            out = self.tf.transform(ps, self.frame, timeout=Duration(seconds=0.1))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"marker -> {self.frame} transform failed: {e}",
                                   throttle_duration_sec=5.0)
            return
        self.target, self.target_id, self.seen_t = out, m.marker_id, self.now_s()
        self.pub_target.publish(out)

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform(self.frame, self.base, rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------ following
    def on_enable(self, req, res):
        self.enabled = bool(req.data)
        if not self.enabled:
            self.cancel("following switched off")
        res.success = True
        res.message = f"following {'ON' if self.enabled else 'OFF'}"
        self.get_logger().info(res.message)
        return res

    def cancel(self, why):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.get_logger().info(f"goal cancelled: {why}")
        self.goal_handle, self.last_goal = None, None

    def tick(self):
        now = self.now_s()
        age = now - self.seen_t if self.target else None
        robot = self.robot_xy()
        dist = None
        if self.target and robot:
            tp = self.target.pose.position
            dist = math.hypot(tp.x - robot[0], tp.y - robot[1])

        if not self.enabled:
            self.state = "tracking" if age is not None and age < self.lost else "idle"
        elif age is None or age > self.lost:
            if self.goal_handle is not None:
                self.cancel(f"marker lost for {self.lost:.0f} s")
            self.state = "lost"
        elif robot is None:
            self.state = "no robot pose"
        elif dist <= self.dist + 0.1:            # within 10 cm of the stop point
            self.state = "close enough"
        else:
            self.state = "following"
            self.send_goal(robot, now)

        self.pub_status.publish(String(data=json.dumps({
            "state": self.state, "enabled": self.enabled, "marker": self.target_id,
            "distance": None if dist is None else round(dist, 2),
            "age_s": None if age is None else round(age, 2)})))

    def send_goal(self, robot, now):
        tp = self.target.pose.position
        dx, dy = tp.x - robot[0], tp.y - robot[1]
        d = math.hypot(dx, dy)
        gx, gy = tp.x - dx / d * self.dist, tp.y - dy / d * self.dist
        if self.last_goal and math.hypot(gx - self.last_goal[0], gy - self.last_goal[1]) < self.regoal:
            return
        if now - self.last_goal_t < self.period:
            return
        if not self.nav.server_is_ready():
            self.state = "Nav2 not ready"
            return
        yaw = math.atan2(dy, dx)                                   # face the marker
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = gx, gy
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub_goal.publish(goal)
        fut = self.nav.send_goal_async(NavigateToPose.Goal(pose=goal))
        fut.add_done_callback(self._accepted)
        self.last_goal, self.last_goal_t = (gx, gy), now

    def _accepted(self, fut):
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().warn("Nav2 rejected the follow goal")
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self._done)

    def _done(self, fut):
        st = fut.result().status
        if st == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn("follow goal aborted by Nav2 (blocked? see Nav2 log)")
            self.last_goal = None          # allow a fresh goal on the next tick


def main():
    rclpy.init()
    node = ArucoFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.cancel("shutting down")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
