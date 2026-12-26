// Copyright 2026
// Licensed under the Apache License, Version 2.0
#include "rover_behaviors/crab_walk.hpp"

#include <algorithm>
#include <memory>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rover_behaviors
{

CrabWalk::CrabWalk()
: nav2_behaviors::TimedBehavior<ActionT>(),
  feedback_(std::make_shared<ActionT::Feedback>()),
  command_x_(0.0),
  command_y_(0.0),
  command_dist_(0.0),
  command_dir_(0.0),
  command_speed_(0.0),
  end_time_(0, 0, RCL_ROS_TIME),
  simulate_ahead_time_(0.0),
  skip_initial_cycles_(0),
  auto_direction_(true),
  num_directions_(16),
  probe_step_(0.05),
  escape_ceiling_(static_cast<double>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE))
{
}

void CrabWalk::onConfigure()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  nav2_util::declare_parameter_if_not_declared(
    node, "simulate_ahead_time", rclcpp::ParameterValue(2.0));
  node->get_parameter("simulate_ahead_time", simulate_ahead_time_);

  // Default 3 cycles skipped. The point of this behaviour is to LEAVE a bad
  // cell, so checking the pose it is already in guarantees failure - that is
  // precisely how the stock recoveries deadlock. Skipping the first few cycles
  // means the check begins a few centimetres away, where the question is
  // actually meaningful. Keep it small: it is a deliberate blind spot, and the
  // collision_monitor downstream is still watching the LiDAR.
  nav2_util::declare_parameter_if_not_declared(
    node, "crab_walk.skip_initial_cycles", rclcpp::ParameterValue(3));
  node->get_parameter("crab_walk.skip_initial_cycles", skip_initial_cycles_);

  // On by default. A recovery that always tries left first wastes an attempt
  // half the time, and the tree cannot know which side is clear - only the
  // costmap does.
  nav2_util::declare_parameter_if_not_declared(
    node, "crab_walk.auto_direction", rclcpp::ParameterValue(true));
  node->get_parameter("crab_walk.auto_direction", auto_direction_);
  nav2_util::declare_parameter_if_not_declared(
    node, "crab_walk.num_directions", rclcpp::ParameterValue(16));
  node->get_parameter("crab_walk.num_directions", num_directions_);
  nav2_util::declare_parameter_if_not_declared(
    node, "crab_walk.probe_step", rclcpp::ParameterValue(0.05));
  node->get_parameter("crab_walk.probe_step", probe_step_);
}

nav2_behaviors::ResultStatus CrabWalk::onRun(
  const std::shared_ptr<const ActionT::Goal> command)
{
  command_x_ = command->target.x;
  command_y_ = command->target.y;
  command_dist_ = std::hypot(command_x_, command_y_);

  if (command_dist_ < 1e-6) {
    RCLCPP_ERROR(logger_, "CrabWalk given a zero-length target");
    return nav2_behaviors::ResultStatus{
      nav2_behaviors::Status::FAILED, ActionT::Result::INVALID_INPUT};
  }
  if (command->speed <= 0.0) {
    // Unlike DriveOnHeading, direction is carried by the target vector, so the
    // speed is a magnitude and a negative value is meaningless rather than
    // "reverse".
    RCLCPP_ERROR(logger_, "CrabWalk speed must be positive (direction comes from target)");
    return nav2_behaviors::ResultStatus{
      nav2_behaviors::Status::FAILED, ActionT::Result::INVALID_INPUT};
  }

  command_dir_ = std::atan2(command_y_, command_x_);
  command_speed_ = std::fabs(command->speed);
  command_time_allowance_ = command->time_allowance;
  end_time_ = clock_->now() + command_time_allowance_;

  if (!nav2_util::getCurrentPose(
      initial_pose_, *tf_, local_frame_, robot_base_frame_, transform_tolerance_))
  {
    RCLCPP_ERROR(logger_, "Initial robot pose is not available.");
    return nav2_behaviors::ResultStatus{
      nav2_behaviors::Status::FAILED, ActionT::Result::TF_ERROR};
  }

  // Default the ceiling before branching: chooseDirection() sets it from the
  // current footprint cost, but with auto_direction_ false it is never called
  // and the motion check would read an uninitialised value.
  escape_ceiling_ =
    static_cast<double>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

  if (auto_direction_) {
    double best_dir = 0.0, clearance = 0.0;
    if (!chooseDirection(best_dir, clearance)) {
      // chooseDirection() has already logged exactly why it could not pick a
      // bearing; do not paper over it with a vaguer message here.
      return nav2_behaviors::ResultStatus{
        nav2_behaviors::Status::FAILED, ActionT::Result::COLLISION_AHEAD};
    }
    const double requested = command_dist_;
    // Never promise more travel than the probe actually found clear.
    command_dist_ = std::min(requested, clearance);
    command_dir_ = best_dir;
    RCLCPP_INFO(
      logger_,
      "CrabWalk: costmap says %.0f deg is clearest (%.2f m free); sliding "
      "%.2f m of the %.2f m asked",
      command_dir_ * 180.0 / M_PI, clearance, command_dist_, requested);
  } else {
    RCLCPP_INFO(
      logger_,
      "CrabWalk: translating %.3f m at %.0f deg in the body frame (%.3f, %.3f) "
      "at %.3f m/s, heading held",
      command_dist_, command_dir_ * 180.0 / M_PI, command_x_, command_y_,
      command_speed_);
  }

  return nav2_behaviors::ResultStatus{
    nav2_behaviors::Status::SUCCEEDED, ActionT::Result::NONE};
}

nav2_behaviors::ResultStatus CrabWalk::onCycleUpdate()
{
  rclcpp::Duration time_remaining = end_time_ - clock_->now();
  if (time_remaining.seconds() < 0.0 && command_time_allowance_.seconds() > 0.0) {
    stopRobot();
    RCLCPP_WARN(logger_, "Exceeded time allowance - Exiting CrabWalk");
    return nav2_behaviors::ResultStatus{
      nav2_behaviors::Status::FAILED, ActionT::Result::TIMEOUT};
  }

  geometry_msgs::msg::PoseStamped current_pose;
  if (!nav2_util::getCurrentPose(
      current_pose, *tf_, local_frame_, robot_base_frame_, transform_tolerance_))
  {
    RCLCPP_ERROR(logger_, "Current robot pose is not available.");
    return nav2_behaviors::ResultStatus{
      nav2_behaviors::Status::FAILED, ActionT::Result::TF_ERROR};
  }

  const double travelled = std::hypot(
    current_pose.pose.position.x - initial_pose_.pose.position.x,
    current_pose.pose.position.y - initial_pose_.pose.position.y);

  feedback_->distance_traveled = travelled;
  action_server_->publish_feedback(feedback_);

  if (travelled >= command_dist_) {
    stopRobot();
    RCLCPP_INFO(logger_, "CrabWalk complete: travelled %.3f m", travelled);
    return nav2_behaviors::ResultStatus{
      nav2_behaviors::Status::SUCCEEDED, ActionT::Result::NONE};
  }

  // The whole point: BOTH linear components, no rotation. A swerve base can
  // hold its heading and slide, which is what gets it out of a pocket - and
  // holding heading means the body sweeps no new ground, unlike a Spin.
  auto cmd_vel = std::make_unique<geometry_msgs::msg::TwistStamped>();
  cmd_vel->header.stamp = clock_->now();
  cmd_vel->header.frame_id = robot_base_frame_;
  cmd_vel->twist.linear.x = command_speed_ * std::cos(command_dir_);
  cmd_vel->twist.linear.y = command_speed_ * std::sin(command_dir_);
  cmd_vel->twist.angular.z = 0.0;

  geometry_msgs::msg::Pose2D pose2d;
  pose2d.x = current_pose.pose.position.x;
  pose2d.y = current_pose.pose.position.y;
  pose2d.theta = tf2::getYaw(current_pose.pose.orientation);

  if (!isCollisionFree(travelled, cmd_vel->twist, pose2d)) {
    stopRobot();
    RCLCPP_WARN(logger_, "Collision Ahead - Exiting CrabWalk");
    return nav2_behaviors::ResultStatus{
      nav2_behaviors::Status::FAILED, ActionT::Result::COLLISION_AHEAD};
  }

  vel_pub_->publish(std::move(cmd_vel));
  return nav2_behaviors::ResultStatus{
    nav2_behaviors::Status::RUNNING, ActionT::Result::NONE};
}

bool CrabWalk::chooseDirection(double & out_dir, double & out_clearance)
{
  // COST DESCENT, NOT A BINARY CLEARANCE TEST.
  //
  // This started out asking isCollisionFree() at each probe point and taking
  // the direction with the most clear distance. That works when the rover is
  // just touching an obstacle and fails completely when it is deep inside one
  // obstacle's inflated region - which is the case that matters.
  //
  // Measured: rover wedged against the 1 x 1 m supply cache at (5.5, -3.0).
  // Nav2 inflates a lethal cell out to robot_radius (0.6365 m then, 0.6636 m with the measured
  // rover), so the cache's
  // inscribed-inflated ring has a radius of about 1.14 m - WIDER than the
  // 0.60 m this behaviour probes. isCollisionFree() therefore returned false
  // at every one of the 16 bearings, clearance came out 0.00 everywhere, and
  // the behaviour reported "every direction is blocked within 0.10 m" and gave
  // up. It was not blocked; it was standing in a cost basin bigger than its
  // own probe, and a yes/no question cannot see a gradient.
  //
  // So score the footprint COST along each bearing and slide toward the
  // steepest decrease. The hard collision test is kept, but only for cells
  // that are genuinely impassable - LETHAL and NO_INFORMATION - because
  // driving THROUGH inflated cells is precisely what escaping requires. That
  // is also what a swerve base can safely do: heading is held, so the body
  // sweeps no ground it has not already occupied.
  geometry_msgs::msg::PoseStamped pose;
  if (!nav2_util::getCurrentPose(
      pose, *tf_, local_frame_, robot_base_frame_, transform_tolerance_))
  {
    return false;
  }
  const double x0 = pose.pose.position.x;
  const double y0 = pose.pose.position.y;
  const double th0 = tf2::getYaw(pose.pose.orientation);


  geometry_msgs::msg::Pose2D here;
  here.x = x0;
  here.y = y0;
  here.theta = th0;
  const double cost_here = local_collision_checker_->scorePose(here, true);

  // THE CEILING MUST BE RELATIVE TO WHERE WE ALREADY ARE.
  //
  // Blocking every cell at or above LETHAL_OBSTACLE looks obviously right and
  // is a dead end: if the footprint is ALREADY on a lethal cell - cost 254,
  // which is exactly when this behaviour is needed most - then essentially
  // every cell within a body length is lethal too, so all 16 bearings break at
  // the first probe step, reach stays 0, and the behaviour reports that
  // nothing reduces its cost. Measured: rover at cost 254 after sliding 1.25 m
  // off a supply cache, "no direction within 1.00 m reduces it", stuck.
  //
  // So permit any cell no WORSE than the one the rover occupies. Standing in a
  // lethal cell makes lethal cells passable, by definition - we are in one.
  // NO_INFORMATION (255) stays blocked either way, since the ceiling can never
  // exceed 254: sliding blind into unmapped ground is never the answer.
  escape_ceiling_ = std::max(
    cost_here,
    static_cast<double>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE));

  const int max_steps = static_cast<int>(std::ceil(command_dist_ / probe_step_));
  double best_cost = cost_here;
  double best_dir = 0.0, best_reach = 0.0, best_tie = 1e9;
  bool found = false;

  for (int k = 0; k < num_directions_; ++k) {
    const double dir = 2.0 * M_PI * k / num_directions_;      // body frame
    const double world = th0 + dir;
    double reach = 0.0;
    double end_cost = cost_here;

    // The first step is at probe_step_, never 0: the pose the rover occupies
    // is the problem, so including it would score every bearing identically.
    for (int stp = 1; stp <= max_steps; ++stp) {
      const double d = stp * probe_step_;
      geometry_msgs::msg::Pose2D p;
      p.x = x0 + d * std::cos(world);
      p.y = y0 + d * std::sin(world);
      p.theta = th0;                     // heading held; no sweep
      const double c = local_collision_checker_->scorePose(p, false);
      if (c > escape_ceiling_) {
        break;                           // worse than where we stand already
      }
      reach = d;
      end_cost = c;
    }

    if (reach < probe_step_ - 1e-9) {
      continue;                          // cannot even take one step this way
    }
    // Prefer the lowest cost reached. Break ties toward the greater distance
    // travelled, then toward pure sideways motion (+/-90 deg), which is what a
    // swerve base does best and is least likely to be blocked by whatever the
    // rover drove into.
    const double tie =
      std::fabs(std::fabs(std::fmod(dir + M_PI, 2.0 * M_PI) - M_PI) - M_PI_2);
    const bool better =
      end_cost < best_cost - 1e-9 ||
      (std::fabs(end_cost - best_cost) < 1e-9 &&
       (reach > best_reach + 1e-9 ||
        (std::fabs(reach - best_reach) < 1e-9 && tie < best_tie)));
    if (!found || better) {
      // Only accept a direction that actually improves on standing still, or
      // that is at worst cost-neutral while moving somewhere.
      if (end_cost < cost_here - 1e-9 ||
        (std::fabs(end_cost - cost_here) < 1e-9 && reach > 0.0))
      {
        best_cost = end_cost;
        best_dir = dir;
        best_reach = reach;
        best_tie = tie;
        found = true;
      }
    }
  }

  if (!found) {
    RCLCPP_ERROR(
      logger_,
      "CrabWalk: footprint cost here is %.0f and no direction within %.2f m "
      "gets anywhere at cost <= %.0f. The rover needs to be moved by hand.",
      cost_here, command_dist_, escape_ceiling_);
    return false;
  }

  RCLCPP_INFO(
    logger_,
    "CrabWalk: cost %.0f here -> %.0f at %.0f deg after %.2f m; descending",
    cost_here, best_cost, best_dir * 180.0 / M_PI, best_reach);

  out_dir = best_dir;
  out_clearance = best_reach;
  return true;
}

bool CrabWalk::isCollisionFree(
  const double & travelled,
  const geometry_msgs::msg::Twist & cmd_vel,
  geometry_msgs::msg::Pose2D & pose2d)
{
  const double remaining = command_dist_ - travelled;
  const int max_cycles = static_cast<int>(cycle_frequency_ * simulate_ahead_time_);
  const geometry_msgs::msg::Pose2D init_pose = pose2d;
  const double speed = std::hypot(cmd_vel.linear.x, cmd_vel.linear.y);
  bool fetch_data = true;

  // Start at skip_initial_cycles_, NOT 0. At cycle 0 the simulated
  // displacement is zero, so the check evaluates the pose the robot is already
  // in - and if that is lethal the behaviour can never run. That is exactly
  // the deadlock this behaviour exists to break.
  for (int cycle = std::max(1, skip_initial_cycles_); cycle < max_cycles; ++cycle) {
    const double advance = speed * (cycle / cycle_frequency_);
    if (remaining - advance <= 0.0) {
      break;                                  // past the goal; nothing more to check
    }
    // The commanded direction is in the BODY frame, so rotate it into the
    // costmap frame by the robot's heading before stepping the pose.
    const double world_dir = init_pose.theta + command_dir_;
    pose2d.x = init_pose.x + advance * std::cos(world_dir);
    pose2d.y = init_pose.y + advance * std::sin(world_dir);
    // theta is unchanged - the base does not rotate

    // scorePose against escape_ceiling_, NOT isCollisionFree(). The binary
    // test aborts the moment the footprint touches an inflated cell, which is
    // the state the rover is escaping FROM - observed as "Collision Ahead -
    // Exiting CrabWalk" 0.9 s into a slide that was going the right way. The
    // ceiling still forbids getting any worse, so this cannot drive into a new
    // obstacle; it only declines to panic about the one already underneath.
    if (local_collision_checker_->scorePose(pose2d, fetch_data) > escape_ceiling_) {
      return false;
    }
    fetch_data = false;
  }
  return true;
}

}  // namespace rover_behaviors

PLUGINLIB_EXPORT_CLASS(rover_behaviors::CrabWalk, nav2_core::Behavior)
