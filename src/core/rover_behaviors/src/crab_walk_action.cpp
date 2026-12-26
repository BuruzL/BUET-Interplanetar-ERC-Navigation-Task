// Copyright 2026
// Licensed under the Apache License, Version 2.0
//
// Behaviour-tree client node for the CrabWalk recovery.
//
// Nav2's own DriveOnHeading BT node cannot drive this: it exposes only a
// scalar `dist_to_travel` port, which it puts in target.x, and the server side
// then refuses any Y component outright. This node exposes the direction as
// well, so a tree can say "slide 0.45 m to the left" - which is the manoeuvre
// that frees a boxed-in swerve rover.
#include <memory>
#include <string>

#include "behaviortree_cpp/behavior_tree.h"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"

namespace rover_behaviors
{

class CrabWalkAction : public nav2_behavior_tree::BtActionNode<
    nav2_msgs::action::DriveOnHeading>
{
  using Action = nav2_msgs::action::DriveOnHeading;

public:
  CrabWalkAction(
    const std::string & xml_tag_name,
    const std::string & action_name,
    const BT::NodeConfiguration & conf)
  : nav2_behavior_tree::BtActionNode<Action>(xml_tag_name, action_name, conf)
  {
  }

  void on_tick() override
  {
    double dist = 0.45, dir_deg = 90.0, speed = 0.12, allowance = 10.0;
    getInput("dist_to_travel", dist);
    getInput("direction_deg", dir_deg);
    getInput("speed", speed);
    getInput("time_allowance", allowance);

    // direction_deg is measured in the BODY frame: 0 = forward, +90 = left,
    // 180 = backward, -90 = right. Resolved into the target vector here so the
    // tree stays readable.
    const double rad = dir_deg * M_PI / 180.0;
    goal_.target.x = dist * std::cos(rad);
    goal_.target.y = dist * std::sin(rad);
    goal_.target.z = 0.0;
    goal_.speed = speed;
    goal_.time_allowance = rclcpp::Duration::from_seconds(allowance);
  }

  BT::NodeStatus on_success() override
  {
    setOutput("error_code_id", Action::Result::NONE);
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus on_aborted() override
  {
    setOutput("error_code_id", result_.result->error_code);
    return BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus on_cancelled() override
  {
    setOutput("error_code_id", Action::Result::NONE);
    return BT::NodeStatus::SUCCESS;
  }

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<double>("dist_to_travel", 0.45, "Distance to slide, m"),
        BT::InputPort<double>(
          "direction_deg", 90.0,
          "Body-frame direction: 0 forward, +90 left, 180 back, -90 right"),
        BT::InputPort<double>("speed", 0.12, "Speed magnitude, m/s"),
        BT::InputPort<double>("time_allowance", 10.0, "Allowed time, s"),
        BT::OutputPort<Action::Result::_error_code_type>(
          "error_code_id", "Crab walk error code"),
      });
  }
};

}  // namespace rover_behaviors

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config)
    {
      return std::make_unique<rover_behaviors::CrabWalkAction>(
        name, "crab_walk", config);
    };
  factory.registerBuilder<rover_behaviors::CrabWalkAction>("CrabWalk", builder);
}
