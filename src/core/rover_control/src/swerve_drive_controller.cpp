#include "rover_control/swerve_drive_controller.hpp"
#include "rover_control/urdf_geometry.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rover_control
{

using CallbackReturn = controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;

controller_interface::CallbackReturn SwerveDriveController::on_init()
{
  try {
    auto n = get_node();
    n->declare_parameter<std::vector<std::string>>("steering_joints", {});
    n->declare_parameter<std::vector<std::string>>("drive_joints", {});
    // No wheelbase or track here: the geometry is read from robot_description.
    // wheel_radius > 0 overrides the URDF's, e.g. to account for tread wear.
    n->declare_parameter<double>("wheel_radius", 0.0);
    n->declare_parameter<double>("steer_limit", M_PI / 2);
    n->declare_parameter<double>("ackermann_max_steer", M_PI / 4);
    n->declare_parameter<double>("max_wheel_speed", 1.5);
    n->declare_parameter<double>("cmd_timeout", 0.5);
    n->declare_parameter<double>("steer_ready_tolerance", 0.14);
    n->declare_parameter<double>("max_linear_accel", 1.5);
    n->declare_parameter<double>("max_angular_accel", 3.0);
    n->declare_parameter<double>("max_steer_rate", 6.0);
    n->declare_parameter<double>("speed_deadband", 0.02);
    n->declare_parameter<double>("steer_full_align", 0.10);
    n->declare_parameter<double>("flip_hysteresis", 0.17);
    n->declare_parameter<double>("steer_resync", 0.6);
    n->declare_parameter<double>("steer_gate", 0.35);
    n->declare_parameter<std::string>("default_mode", "swerve");
    n->declare_parameter<bool>("publish_odom", true);
    n->declare_parameter<bool>("publish_tf", false);
    n->declare_parameter<std::string>("odom_frame_id", "odom");
    n->declare_parameter<std::string>("base_frame_id", "base_link");
    // Diagonals (x y z roll pitch yaw) of the published odometry covariance.
    // They MUST be non-zero: an EKF reads zero covariance as a perfect
    // measurement and lets it override every other source. Pose is huge
    // because only the twist is meant to be fused.
    n->declare_parameter<std::vector<double>>(
      "pose_covariance_diagonal", {1e6, 1e6, 1e6, 1e6, 1e6, 1e6});
    n->declare_parameter<std::vector<double>>(
      "twist_covariance_diagonal", {1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2});
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SwerveDriveController::on_configure(
  const rclcpp_lifecycle::State &)
{
  auto n = get_node();
  steering_joints_ = n->get_parameter("steering_joints").as_string_array();
  drive_joints_ = n->get_parameter("drive_joints").as_string_array();

  if (steering_joints_.size() != kNumWheels || drive_joints_.size() != kNumWheels) {
    RCLCPP_ERROR(
      n->get_logger(),
      "need exactly %zu steering and %zu drive joints in FL, FR, BL, BR order "
      "(got %zu and %zu)",
      kNumWheels, kNumWheels, steering_joints_.size(), drive_joints_.size());
    return CallbackReturn::ERROR;
  }

  geom_.steer_limit_rad = n->get_parameter("steer_limit").as_double();
  geom_.ackermann_max_steer_rad = n->get_parameter("ackermann_max_steer").as_double();
  max_wheel_speed_ms_ = n->get_parameter("max_wheel_speed").as_double();
  cmd_timeout_s_ = n->get_parameter("cmd_timeout").as_double();
  steer_ready_tol_rad_ = n->get_parameter("steer_ready_tolerance").as_double();
  max_linear_accel_ = n->get_parameter("max_linear_accel").as_double();
  max_angular_accel_ = n->get_parameter("max_angular_accel").as_double();
  max_steer_rate_ = n->get_parameter("max_steer_rate").as_double();
  speed_deadband_ = n->get_parameter("speed_deadband").as_double();
  steer_full_align_rad_ = n->get_parameter("steer_full_align").as_double();
  flip_hysteresis_ = n->get_parameter("flip_hysteresis").as_double();
  steer_resync_rad_ = n->get_parameter("steer_resync").as_double();
  steer_gate_rad_ = n->get_parameter("steer_gate").as_double();
  publish_odom_ = n->get_parameter("publish_odom").as_bool();
  publish_tf_ = n->get_parameter("publish_tf").as_bool();
  odom_frame_ = n->get_parameter("odom_frame_id").as_string();
  base_frame_ = n->get_parameter("base_frame_id").as_string();
  pose_cov_ = n->get_parameter("pose_covariance_diagonal").as_double_array();
  twist_cov_ = n->get_parameter("twist_covariance_diagonal").as_double_array();
  if (pose_cov_.size() != 6 || twist_cov_.size() != 6) {
    RCLCPP_ERROR(n->get_logger(), "pose/twist_covariance_diagonal need 6 values each");
    return CallbackReturn::ERROR;
  }

  const auto want = n->get_parameter("default_mode").as_string();
  Mode initial;
  if (!fromString(want, initial)) {
    RCLCPP_ERROR(n->get_logger(), "default_mode '%s' is not a known mode", want.c_str());
    return CallbackReturn::ERROR;
  }
  mode_.store(initial);

  // Wheel positions, radius and joint directions all come from the URDF, so
  // they cannot drift away from the description robot_state_publisher draws.
  std::string report;
  if (!geometryFromUrdf(
      get_robot_description(), base_frame_, steering_joints_, drive_joints_,
      n->get_parameter("wheel_radius").as_double(), geom_, report))
  {
    RCLCPP_ERROR(n->get_logger(), "drivetrain geometry: %s", report.c_str());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(n->get_logger(), "drivetrain geometry %s", report.c_str());

  // Best effort, depth 1: a command stream is latest-wins, so queuing or
  // retransmitting a stale command only adds latency. A RELIABLE publisher
  // (an autonomy stack) is still compatible with a BEST_EFFORT subscriber --
  // the reverse is what silently delivers nothing.
  cmd_sub_ = n->create_subscription<geometry_msgs::msg::Twist>(
    "~/cmd_vel", rclcpp::QoS(1).best_effort(),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
      StampedCommand c;
      c.twist = *msg;
      c.received_seconds = get_node()->get_clock()->now().seconds();
      c.valid = true;
      cmd_buffer_.writeFromNonRT(c);
    });

  // Mode switching is a latched String rather than a service, so the web GUI,
  // a joystick node and the command line can all drive it the same way and
  // every subscriber sees the current mode on connect.
  mode_pub_ = n->create_publisher<std_msgs::msg::String>(
    "~/current_mode", rclcpp::QoS(1).transient_local());
  mode_sub_ = n->create_subscription<std_msgs::msg::String>(
    "~/set_mode", rclcpp::QoS(1),
    [this](const std_msgs::msg::String::SharedPtr msg) {
      Mode m;
      if (!fromString(msg->data, m)) {
        RCLCPP_WARN(
          get_node()->get_logger(), "ignoring unknown mode '%s'", msg->data.c_str());
        return;
      }
      mode_.store(m);
      std_msgs::msg::String out;
      out.data = toString(m);
      mode_pub_->publish(out);
      RCLCPP_INFO(get_node()->get_logger(), "mode -> %s", out.data.c_str());
    });

  if (publish_odom_) {
    odom_pub_ = n->create_publisher<nav_msgs::msg::Odometry>("~/odom",
      rclcpp::SystemDefaultsQoS());
    rt_odom_ =
      std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(odom_pub_);
  }
  if (publish_tf_) {
    tf_pub_ = n->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::SystemDefaultsQoS());
    rt_tf_ =
      std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(tf_pub_);
  }

  RCLCPP_INFO(n->get_logger(), "configured, default mode %s", toString(mode_.load()));
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SwerveDriveController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = interface_configuration_type::INDIVIDUAL;
  for (const auto & j : steering_joints_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
  }
  for (const auto & j : drive_joints_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return cfg;
}

controller_interface::InterfaceConfiguration
SwerveDriveController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = interface_configuration_type::INDIVIDUAL;
  for (const auto & j : steering_joints_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
  }
  for (const auto & j : drive_joints_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return cfg;
}

controller_interface::CallbackReturn SwerveDriveController::on_activate(
  const rclcpp_lifecycle::State &)
{
  // Seed the targets from where the wheels actually are, so activating cannot
  // command a jump to zero.
  for (size_t i = 0; i < kNumWheels; ++i) {
    targets_[i].angle_rad = measuredAngle(i, 0.0);
    targets_[i].speed_ms = 0.0;
  }
  cmd_buffer_.writeFromNonRT(StampedCommand{});
  last_cmd_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  ramp_vx_ = ramp_vy_ = ramp_wz_ = 0.0;
  odom_x_ = odom_y_ = odom_yaw_ = 0.0;

  std_msgs::msg::String out;
  out.data = toString(mode_.load());
  mode_pub_->publish(out);
  RCLCPP_INFO(get_node()->get_logger(), "activated in %s mode", out.data.c_str());
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SwerveDriveController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  // Stop the wheels but leave the steering where it is: releasing control
  // should not swing the modules.
  for (size_t i = 0; i < kNumWheels; ++i) {
    (void)command_interfaces_[kNumWheels + i].set_value(0.0);
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type SwerveDriveController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto cmd = *cmd_buffer_.readFromRT();
  // One read per cycle: the mode can change from the subscription thread, and
  // a cycle that saw two different modes would ramp one field and solve another.
  const Mode mode = mode_.load();

  // `valid` false means nothing has ever arrived; treat that as stale rather
  // than as "received at time zero".
  const double age = cmd.valid ? (time.seconds() - cmd.received_seconds) : 0.0;
  const bool stale = !cmd.valid || age > cmd_timeout_s_ || age < -1.0;

  const double want_vx = stale ? 0.0 : cmd.twist.linear.x;
  const double want_vy = stale ? 0.0 : cmd.twist.linear.y;
  const double want_wz = stale ? 0.0 : cmd.twist.angular.z;

  // Slew-limit the body command. A key press or a released joystick is a STEP,
  // and stepping a swerve base makes the wheels scrub and the chassis lurch.
  // Limiting the rate of change here (rather than filtering, which would add
  // lag to the start of motion too) keeps the response immediate while the
  // ramp stays inside what the drivetrain can actually deliver.
  const double dt = period.seconds();
  auto slew = [dt](double target, double current, double max_rate) {
      const double max_delta = max_rate * dt;
      return current + std::clamp(target - current, -max_delta, max_delta);
    };
  double vx = want_vx, vy = want_vy, wz = want_wz;
  if (dt > 0.0) {
    // ACKERMANN and CRAB carry ANGLES in these fields, not velocities, so only
    // the speed component may be ramped -- ramping an angle would make the
    // steering lag the stick for no benefit.
    if (mode == Mode::SWERVE) {
      ramp_vx_ = slew(want_vx, ramp_vx_, max_linear_accel_);
      ramp_vy_ = slew(want_vy, ramp_vy_, max_linear_accel_);
      ramp_wz_ = slew(want_wz, ramp_wz_, max_angular_accel_);
      vx = ramp_vx_; vy = ramp_vy_; wz = ramp_wz_;
    } else if (mode == Mode::SPOT) {
      ramp_wz_ = slew(want_wz, ramp_wz_, max_angular_accel_);
      wz = ramp_wz_;
    } else {
      ramp_vx_ = slew(want_vx, ramp_vx_, max_linear_accel_);
      vx = ramp_vx_;
    }
  }

  // Re-seed any steering target that has drifted far from the wheel's measured
  // angle: the zero changed underneath us (capture_zero, another controller
  // moved the wheel, a driver reboot). Continuing from the stale target would
  // command old_angle measured from the NEW zero - past the mechanical stop.
  for (size_t i = 0; i < kNumWheels; ++i) {
    const double actual = measuredAngle(i, targets_[i].angle_rad);
    if (std::abs(targets_[i].angle_rad - actual) > steer_resync_rad_) {
      targets_[i].angle_rad = std::clamp(actual, -geom_.steer_limit_rad, geom_.steer_limit_rad);
      if (!resync_warned_[i]) {
        RCLCPP_WARN(get_node()->get_logger(),
          "wheel %zu: steering target re-seeded from the measured angle (%.2f rad) - the "
          "module is more than steer_resync behind its target (servo lagging, zero changed, "
          "or moved externally)", i, actual);
        resync_warned_[i] = true;
      }
    } else {
      resync_warned_[i] = false;
    }
  }
  const Targets previous = targets_;

  // Below the deadband the command has no meaningful direction (MPPI noise,
  // a stick resting off-centre): hold the angles and stop. This is a test on
  // the WHOLE twist, never per module - see "kinematically consistent swerve"
  // in swerve_kinematics.hpp.
  const bool idle = std::abs(vx) < speed_deadband_ && std::abs(vy) < speed_deadband_ &&
    std::abs(wz) < speed_deadband_;

  Targets want;
  switch (mode) {
    case Mode::SWERVE:
      want = idle ? hold(previous) :
        consistentSwerve(geom_, vx, vy, wz, previous, flip_hysteresis_);
      break;
    case Mode::SPOT:
      want = std::abs(wz) < speed_deadband_ ? hold(previous) :
        consistentSwerve(geom_, 0.0, 0.0, wz, previous, flip_hysteresis_);
      break;
    case Mode::CRAB:
      // linear.y carries the crab heading in radians; linear.x the speed. A
      // crab command is an angle plus a speed, which does not fit a Twist's
      // usual meaning, so the mapping is declared here rather than implied.
      want = crab(geom_, stale ? previous[0].angle_rad : vy, vx);
      break;
    case Mode::ACKERMANN:
      // angular.z carries the virtual front steer angle in radians, linear.x
      // the forward speed, linear.y the rear counter-steer ratio.
      want = ackermann(geom_, stale ? previous[0].angle_rad : wz, vx, vy);
      break;
  }
  want = desaturate(want, max_wheel_speed_ms_);

  // Steering setpoints move TOGETHER, at most max_steer_rate for the module
  // with the furthest to go: every module starts and finishes its swing at the
  // same time, instead of the fast ones arriving while the slow ones are still
  // half way (the "FL +45 / FR -45" configurations).
  targets_ = (dt > 0.0) ? syncSlew(want, previous, max_steer_rate_ * dt) : want;
  // Never command past the mechanical range, whatever happened above.
  for (auto & t : targets_) {
    t.angle_rad = std::clamp(t.angle_rad, -geom_.steer_limit_rad, geom_.steer_limit_rad);
  }

  // ONE drive factor for all wheels, from the worst error between where the
  // wheels must end up (`want`) and where they are. While any module is still
  // swinging, every wheel slows together - which is the same as slowing the
  // twist, so the wheels never fight. Full speed within steer_full_align, held
  // beyond steer_gate.
  double worst = 0.0;
  for (size_t i = 0; i < kNumWheels; ++i) {
    const double actual = measuredAngle(i, targets_[i].angle_rad);
    worst = std::max(worst, std::abs(want[i].angle_rad - actual));
  }
  steer_ready_ = worst <= steer_ready_tol_rad_;
  const double drive_scale = stale ? 0.0 : alignmentFactor(worst, steer_full_align_rad_,
      steer_gate_rad_);

  // Body terms -> joint terms. The signs come from the URDF joint axes, so a
  // joint value means the same thing here as it does to robot_state_publisher.
  for (size_t i = 0; i < kNumWheels; ++i) {
    (void)command_interfaces_[i].set_value(geom_.steer_sign[i] * targets_[i].angle_rad);
    const double wheel_rads = msToRads(geom_, targets_[i].speed_ms) * drive_scale;
    (void)command_interfaces_[kNumWheels + i].set_value(geom_.drive_sign[i] * wheel_rads);
  }

  updateOdometry(time, period);
  return controller_interface::return_type::OK;
}

double SwerveDriveController::measuredAngle(size_t i, double fallback) const
{
  const auto v = state_interfaces_[i].get_optional();
  return v ? geom_.steer_sign[i] * *v : fallback;
}

void SwerveDriveController::updateOdometry(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!publish_odom_ && !publish_tf_) {return;}
  const double dt = period.seconds();
  if (dt <= 0.0) {return;}

  PerWheel angle{}, speed{};
  for (size_t i = 0; i < kNumWheels; ++i) {
    angle[i] = measuredAngle(i, 0.0);
    speed[i] = geom_.drive_sign[i] *
      radsToMs(geom_, state_interfaces_[kNumWheels + i].get_optional().value_or(0.0));
  }
  const auto tw = bodyTwist(geom_, angle, speed);
  const double vx = tw.vx, vy = tw.vy, wz = tw.wz;

  // Rotate the body velocity by the heading at the MIDDLE of the step
  // (second-order), then advance the heading.
  const double yaw_mid = odom_yaw_ + 0.5 * wz * dt;
  odom_x_ += (vx * std::cos(yaw_mid) - vy * std::sin(yaw_mid)) * dt;
  odom_y_ += (vx * std::sin(yaw_mid) + vy * std::cos(yaw_mid)) * dt;
  odom_yaw_ = std::atan2(std::sin(odom_yaw_ + wz * dt), std::cos(odom_yaw_ + wz * dt));
  const double qz = std::sin(odom_yaw_ / 2.0), qw = std::cos(odom_yaw_ / 2.0);

  if (rt_odom_ && rt_odom_->trylock()) {
    auto & m = rt_odom_->msg_;
    m.header.stamp = time;
    m.header.frame_id = odom_frame_;
    m.child_frame_id = base_frame_;
    m.pose.pose.position.x = odom_x_;
    m.pose.pose.position.y = odom_y_;
    m.pose.pose.orientation.z = qz;
    m.pose.pose.orientation.w = qw;
    m.twist.twist.linear.x = vx;
    m.twist.twist.linear.y = vy;
    m.twist.twist.angular.z = wz;
    for (size_t i = 0; i < 6; ++i) {
      m.pose.covariance[i * 7] = pose_cov_[i];
      m.twist.covariance[i * 7] = twist_cov_[i];
    }
    rt_odom_->unlockAndPublish();
  }
  if (rt_tf_ && rt_tf_->trylock()) {
    auto & m = rt_tf_->msg_;
    m.transforms.resize(1);
    auto & t = m.transforms[0];
    t.header.stamp = time;
    t.header.frame_id = odom_frame_;
    t.child_frame_id = base_frame_;
    t.transform.translation.x = odom_x_;
    t.transform.translation.y = odom_y_;
    t.transform.rotation.z = qz;
    t.transform.rotation.w = qw;
    rt_tf_->unlockAndPublish();
  }
}

}  // namespace rover_control

PLUGINLIB_EXPORT_CLASS(
  rover_control::SwerveDriveController, controller_interface::ControllerInterface)
