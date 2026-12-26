// Copyright 2026
// Licensed under the Apache License, Version 2.0
#ifndef ROVER_BEHAVIORS__CRAB_WALK_HPP_
#define ROVER_BEHAVIORS__CRAB_WALK_HPP_

#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"

namespace rover_behaviors
{

/**
 * @brief Translate sideways (crab walk) to escape a lethal costmap cell.
 *
 * WHY THIS BEHAVIOUR EXISTS
 * -------------------------
 * Nav2's stock recoveries cannot free a rover whose footprint is inside a
 * lethal cell. Observed directly: the planner refuses a blocked start, and
 * Spin and BackUp both abort with "Collision Ahead - Exiting ..." having moved
 * nothing at all, so a fresh reachable goal is accepted and then aborted after
 * 0.07 m. Two properties of the stock behaviours cause that:
 *
 *   1. DriveOnHeading (and BackUp, which is a specialisation of it) refuses
 *      anything but pure X motion - it explicitly logs "DrivingOnHeading in Y
 *      and Z not supported" and forces cmd_vel.linear.y = 0. A swerve rover
 *      can translate in ANY direction without rotating, and sliding sideways
 *      is exactly what gets a boxed-in robot out. Rotating does not: a Spin
 *      sweeps the whole body through the obstacle, which is why Spin is the
 *      first thing to fail.
 *
 *   2. Their collision check starts at cycle 0, where the simulated position
 *      change is zero - so it evaluates the pose the robot is ALREADY in. If
 *      that pose is lethal the behaviour fails immediately, by construction,
 *      and can never be used to leave a bad cell. This one starts the check at
 *      the first genuinely-different pose instead, so it asks "is where I am
 *      GOING clear?" rather than "is where I am clear?".
 *
 * Reuses the DriveOnHeading action type rather than defining a new one, and
 * interprets target as a 2D body-frame displacement: target.x forward,
 * target.y left. Distance is hypot(x, y) and the heading is held throughout.
 */
class CrabWalk : public nav2_behaviors::TimedBehavior<nav2_msgs::action::DriveOnHeading>
{
  using ActionT = nav2_msgs::action::DriveOnHeading;
  using CostmapInfoType = nav2_core::CostmapInfoType;

public:
  CrabWalk();
  ~CrabWalk() = default;

  nav2_behaviors::ResultStatus onRun(
    const std::shared_ptr<const ActionT::Goal> command) override;

  nav2_behaviors::ResultStatus onCycleUpdate() override;

  CostmapInfoType getResourceInfo() override {return CostmapInfoType::LOCAL;}

protected:
  void onConfigure() override;

  /// Simulate forward along the commanded 2D direction and check the costmap.
  bool isCollisionFree(
    const double & travelled,
    const geometry_msgs::msg::Twist & cmd_vel,
    geometry_msgs::msg::Pose2D & pose2d);

  /**
   * @brief Pick the escape direction by probing the costmap.
   *
   * Samples num_directions_ bearings around the robot and, for each, steps
   * outward testing the footprint until it hits something. The direction with
   * the most clearance wins. Ties break toward sideways travel, because that
   * is the manoeuvre a swerve base does best and the one least likely to be
   * blocked by whatever the robot was driving at.
   *
   * @param[out] out_dir chosen body-frame bearing, rad
   * @param[out] out_clearance free distance along it, m
   * @return false if every direction is blocked immediately
   */
  bool chooseDirection(double & out_dir, double & out_clearance);

  ActionT::Feedback::SharedPtr feedback_;
  geometry_msgs::msg::PoseStamped initial_pose_;

  double command_x_;          ///< body-frame forward component, m
  double command_y_;          ///< body-frame left component, m
  double command_dist_;       ///< hypot of the two, m
  double command_dir_;        ///< atan2(y, x), rad, in the body frame
  double command_speed_;      ///< magnitude, m/s
  rclcpp::Duration command_time_allowance_{0, 0};
  rclcpp::Time end_time_;
  double simulate_ahead_time_;
  /// Skip this many cycles of the collision check at the start, so the
  /// behaviour is allowed to leave a cell it is already inside.
  int skip_initial_cycles_;
  /// Choose the direction from the costmap instead of obeying the commanded
  /// one. On by default: a fixed left-then-right recovery wastes an attempt
  /// whenever the obstacle happens to be on the side it tries first.
  bool auto_direction_;
  int num_directions_;
  double probe_step_;
  /// Highest footprint cost this escape may pass through, fixed when the
  /// behaviour starts. It is relative to where the rover already stands: an
  /// absolute ceiling makes escape impossible from a lethal cell, because
  /// every neighbour of a lethal cell is usually lethal too.
  double escape_ceiling_;
};

}  // namespace rover_behaviors

#endif  // ROVER_BEHAVIORS__CRAB_WALK_HPP_
