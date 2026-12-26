// ros2_control controller for a 4-wheel independent-steering rover.
//
// Claims  position on the four steering joints
//         velocity on the four drive joints
// Reads   ~/cmd_vel (geometry_msgs/Twist), normally remapped from twist_mux
// Serves  ~/set_mode  to switch swerve / ackermann / spot / crab at runtime
// Geometry  read from robot_description: steering-axis positions, wheel
//           offsets, radius and joint directions (urdf_geometry.hpp)
// Publishes ~/odom, and optionally TF odom->base, from wheel feedback
//
// WHY MODES LIVE IN ONE CONTROLLER
// --------------------------------
// swerve, ackermann, spot and crab all claim the same eight interfaces and all
// reduce to the same per-module (angle, speed). Making each a separate
// controller would mean a deactivate/activate round trip through the
// controller_manager to change driving style, which drops the command for a
// cycle and re-seeds the steering setpoints. Switching a parameter inside one
// controller is atomic from the drivetrain's point of view.
//
// Per-joint manual jogging IS a separate controller (forward_position_
// controller), because it claims different interfaces and genuinely is a
// different mode of operation - that switch goes through the controller_manager
// exactly as it should.
//
// SAFETY
// ------
//   * cmd_vel older than cmd_timeout zeroes the drive speeds; steering angles
//     are HELD, because an angle is a position, not a velocity
//   * the four modules always form ONE rigid-body configuration (common
//     rotation centre): angles from one twist, steering slewed in sync, and
//     one drive factor for all wheels that falls to zero while any module is
//     more than steer_gate from where it has to be (swerve_kinematics.hpp,
//     "kinematically consistent swerve")
//   * steering never commanded past +/-steer_limit; at the +/-90 deg boundary
//     a module clamps (up to flip_hysteresis) rather than flipping 180 deg
#ifndef ROVER_CONTROL__SWERVE_DRIVE_CONTROLLER_HPP_
#define ROVER_CONTROL__SWERVE_DRIVE_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "rover_control/swerve_kinematics.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace rover_control
{

class SwerveDriveController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void updateOdometry(const rclcpp::Time & time, const rclcpp::Duration & period);
  /// Steering state of module i in BODY terms (URDF axis sign applied).
  double measuredAngle(size_t i, double fallback) const;

  std::vector<std::string> steering_joints_;
  std::vector<std::string> drive_joints_;
  Geometry geom_;

  double cmd_timeout_s_{0.5};
  // Smoothing. These shape the command INSIDE the controller rather than in
  // the GUI, so a joystick, a keyboard and an autonomy stack all get the same
  // ride without each reimplementing it -- and so smoothing costs no latency
  // at the start of motion, only a bounded rate of change afterwards.
  double max_linear_accel_{1.5};      // [m/s^2]
  double max_angular_accel_{3.0};     // [rad/s^2]
  double max_steer_rate_{6.0};        // [rad/s] steering setpoint slew
  double speed_deadband_{0.02};       // [m/s] below this, hold the angles
  double flip_hysteresis_{0.17};      // [rad] clamp at +/-limit instead of flipping, up to this
  double steer_full_align_rad_{0.10}; // [rad] worst steering error still driven at full speed
  double steer_gate_rad_{0.35};       // [rad] worst error from which the drive is held
  double steer_resync_rad_{0.6};      // [rad] target further than this from measured -> re-seed
  std::array<bool, 4> resync_warned_{};
  double steer_ready_tol_rad_{0.14};
  double max_wheel_speed_ms_{1.5};
  bool publish_odom_{true};
  bool publish_tf_{false};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
  std::vector<double> pose_cov_, twist_cov_;

  // Written by the set_mode subscription, read by the real-time update.
  std::atomic<Mode> mode_{Mode::SWERVE};
  double ramp_vx_{0.0}, ramp_vy_{0.0}, ramp_wz_{0.0};
  Targets targets_{};
  bool steer_ready_{false};

  /// A command plus the time it ARRIVED. twist_mux publishes unstamped Twist
  /// (its use_stamped applies to inputs and output alike, and
  /// teleop_twist_keyboard only speaks unstamped), so staleness is measured
  /// from receipt here rather than from a publisher-supplied stamp. That is
  /// also the more robust measure: it cannot be fooled by clock skew between
  /// the sender and this node.
  struct StampedCommand
  {
    geometry_msgs::msg::Twist twist;
    double received_seconds{0.0};
    bool valid{false};
  };
  realtime_tools::RealtimeBuffer<StampedCommand> cmd_buffer_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;

  std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::Odometry>> odom_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> rt_odom_;
  std::shared_ptr<rclcpp::Publisher<tf2_msgs::msg::TFMessage>> tf_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>> rt_tf_;

  double odom_x_{0.0}, odom_y_{0.0}, odom_yaw_{0.0};
  rclcpp::Time last_cmd_stamp_{0, 0, RCL_ROS_TIME};
};

}  // namespace rover_control
#endif  // ROVER_CONTROL__SWERVE_DRIVE_CONTROLLER_HPP_
