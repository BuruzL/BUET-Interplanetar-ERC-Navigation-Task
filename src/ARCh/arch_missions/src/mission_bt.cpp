// ARCh 2027 Task 12 (Excavation & Autonomy) - mission behaviour tree executor.
//
// Runs behavior_trees/task12_mission.xml with BehaviorTree.CPP v4 on top of
// Nav2. Zones and poses come from config/task12_mission.yaml in the ARENA frame
// (the organisers' schematic, rule 12.4.3) and are converted to the map frame
// through TF arena -> map when the AprilTag localiser publishes it, otherwise
// from the known start pose (map origin = where the rover started).
//
// Custom tree nodes
//   WaitForSystem   RUNNING until Nav2 and map -> base_footprint are up
//   NavigateTo      Nav2 NavigateToPose to a named pose (pose.<name>)
//   FinalApproach   precise spot turn + straight drive onto a pose (dig / dump)
//   Excavate        rover_interfaces/action/Excavate (dig | dump | stow)
//   RoverInZone     footprint vs zone.<name>: mode any | all | none
//   TimeLeft        SUCCESS while more than min_s of task time remains
//   ActivityDone    records a scoring activity (once) on /mission/status
//   Log             prints a message, always SUCCESS
//
// Live view: every status change is published as JSON on /mission/bt_status
// (tree structure latched on /mission/bt_tree) for bt_viewer.py, and a
// Groot2 publisher listens on port 1667 for Groot2.
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/decorators/subtree_node.h"
#include "behaviortree_cpp/loggers/abstract_logger.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rover_interfaces/action/excavate.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using Excavate = rover_interfaces::action::Excavate;

namespace
{
std::string esc(const std::string & s)
{
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') {o += '\\';}
    if (c == '\n') {o += "\\n"; continue;}
    o += c;
  }
  return o;
}
double nowS(const rclcpp::Node::SharedPtr & n) {return n->get_clock()->now().seconds();}
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

// ---------------------------------------------------------------------------
// Shared mission state: geometry, TF, scoring record, status publishing
// ---------------------------------------------------------------------------
struct Pose2 {double x{0}, y{0}, yaw{0};};

class Mission
{
public:
  explicit Mission(rclcpp::Node::SharedPtr node)
  : node_(node), tf_(std::make_shared<tf2_ros::Buffer>(node->get_clock())),
    tfl_(std::make_shared<tf2_ros::TransformListener>(*tf_))
  {
    global_frame_ = param<std::string>("global_frame", "map");
    base_frame_ = param<std::string>("base_frame", "base_footprint");
    arena_frame_ = param<std::string>("arena_frame", "arena");
    use_arena_tf_ = param<bool>("use_arena_tf", true);
    task_time_s_ = param<double>("task_time_s", 2100.0);
    auto sp = param<std::vector<double>>("start_pose_in_arena", {1.0, 0.0, 0.0});
    start_ = Pose2{sp.at(0), sp.at(1), sp.at(2) * M_PI / 180.0};
    footprint_ = param<std::vector<double>>("footprint_half", {0.53, 0.43});
    // zone.<name>: [x_min, x_max, y_min, y_max]   pose.<name>: [x, y, yaw_deg]
    std::map<std::string, rclcpp::Parameter> zp, pp;
    node_->get_parameters("zone", zp);
    node_->get_parameters("pose", pp);
    for (const auto & [name, p] : zp) {zones_[name] = p.as_double_array();}
    for (const auto & [name, p] : pp) {
      auto v = p.as_double_array();
      poses_[name] = Pose2{v.at(0), v.at(1), v.at(2) * M_PI / 180.0};
    }
    status_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/mission/status", rclcpp::QoS(1).transient_local());
    RCLCPP_INFO(node_->get_logger(), "mission: %zu zones, %zu poses, task time %.0f s",
      zones_.size(), poses_.size(), task_time_s_);
  }

  template<typename T> T param(const std::string & n, const T & d)
  {
    if (!node_->has_parameter(n)) {node_->declare_parameter<T>(n, d);}
    return node_->get_parameter(n).get_value<T>();
  }

  // arena -> global frame: TF if the AprilTag localiser publishes it, else
  // the start pose (FAST-LIO / SC-PGO put the map origin where the rover started).
  Pose2 toGlobal(const Pose2 & a)
  {
    if (use_arena_tf_) {
      try {
        auto t = tf_->lookupTransform(global_frame_, arena_frame_, tf2::TimePointZero);
        const double yaw = yawOf(t.transform.rotation);
        const double c = std::cos(yaw), s = std::sin(yaw);
        if (!via_tf_) {
          RCLCPP_INFO(node_->get_logger(), "mission: arena frame from TF (%s -> %s)",
            arena_frame_.c_str(), global_frame_.c_str());
          via_tf_ = true;
        }
        return Pose2{t.transform.translation.x + c * a.x - s * a.y,
          t.transform.translation.y + s * a.x + c * a.y, a.yaw + yaw};
      } catch (const tf2::TransformException &) {
      }
    }
    via_tf_ = false;
    const double dx = a.x - start_.x, dy = a.y - start_.y;
    const double c = std::cos(-start_.yaw), s = std::sin(-start_.yaw);
    return Pose2{c * dx - s * dy, s * dx + c * dy, a.yaw - start_.yaw};
  }

  bool robot(Pose2 & out)
  {
    try {
      auto t = tf_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
      out = Pose2{t.transform.translation.x, t.transform.translation.y,
        yawOf(t.transform.rotation)};
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  // footprint corners of the rover, in the ARENA frame (zones are axis-aligned there)
  bool footprintInArena(std::vector<Pose2> & corners)
  {
    Pose2 r;
    if (!robot(r)) {return false;}
    // global -> arena: invert toGlobal by probing two points
    const Pose2 o = toGlobal(Pose2{0, 0, 0});
    const double c = std::cos(-o.yaw), s = std::sin(-o.yaw);
    corners.clear();
    for (int sx : {-1, 1}) {
      for (int sy : {-1, 1}) {
        const double bx = sx * footprint_.at(0), by = sy * footprint_.at(1);
        const double gx = r.x + std::cos(r.yaw) * bx - std::sin(r.yaw) * by;
        const double gy = r.y + std::sin(r.yaw) * bx + std::cos(r.yaw) * by;
        const double dx = gx - o.x, dy = gy - o.y;
        corners.push_back(Pose2{c * dx - s * dy, s * dx + c * dy, 0});
      }
    }
    return true;
  }

  double elapsed() {return start_time_ < 0 ? 0.0 : nowS(node_) - start_time_;}
  double timeLeft() {return task_time_s_ - elapsed();}
  void startClock() {if (start_time_ < 0) {start_time_ = nowS(node_);}}

  void activity(const std::string & id, const std::string & name, int points)
  {
    std::lock_guard<std::mutex> l(m_);
    if (done_.count(id)) {return;}
    done_[id] = {name, points, elapsed()};
    RCLCPP_INFO(node_->get_logger(), "\033[32mACTIVITY %s DONE: %s (+%d pts) at %.0f s\033[0m",
      id.c_str(), name.c_str(), points, elapsed());
    publishStatus();
  }

  void setPhase(const std::string & p) {std::lock_guard<std::mutex> l(m_); phase_ = p; publishStatus();}
  void addVolume(double v) {std::lock_guard<std::mutex> l(m_); deposited_cm3_ += v; publishStatus();}
  void cycleDone() {std::lock_guard<std::mutex> l(m_); ++cycles_; publishStatus();}

  void publishStatus()
  {
    std::ostringstream o;
    int total = 0;
    o << "{\"phase\":\"" << esc(phase_) << "\",\"elapsed_s\":" << elapsed()
      << ",\"time_left_s\":" << timeLeft() << ",\"cycles\":" << cycles_
      << ",\"deposited_cm3\":" << deposited_cm3_ << ",\"arena_via_tf\":"
      << (via_tf_ ? "true" : "false") << ",\"activities\":[";
    bool first = true;
    for (const auto & [id, a] : done_) {
      o << (first ? "" : ",") << "{\"id\":\"" << esc(id) << "\",\"name\":\"" << esc(a.name)
        << "\",\"points\":" << a.points << ",\"t\":" << a.t << "}";
      total += a.points;
      first = false;
    }
    o << "],\"points\":" << total << "}";
    std_msgs::msg::String m;
    m.data = o.str();
    status_pub_->publish(m);
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  std::string global_frame_, base_frame_, arena_frame_;
  bool use_arena_tf_{true}, via_tf_{false};
  double task_time_s_{2100}, start_time_{-1}, deposited_cm3_{0};
  int cycles_{0};
  Pose2 start_;
  std::vector<double> footprint_;
  std::map<std::string, std::vector<double>> zones_;
  std::map<std::string, Pose2> poses_;
  struct Act {std::string name; int points; double t;};
  std::map<std::string, Act> done_;
  std::string phase_{"waiting"};
  std::mutex m_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};
using MissionPtr = std::shared_ptr<Mission>;

// ---------------------------------------------------------------------------
// Tree nodes
// ---------------------------------------------------------------------------
class WaitForSystem : public BT::StatefulActionNode
{
public:
  WaitForSystem(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::StatefulActionNode(n, c), m_(m),
    nav_(rclcpp_action::create_client<NavigateToPose>(m->node_, "navigate_to_pose")),
    state_(m->node_->create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state")) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override
  {
    m_->setPhase("waiting for Nav2 + localisation");
    active_ = false;
    return onRunning();
  }
  // Ready = map -> base_footprint resolves AND bt_navigator is ACTIVE. The
  // action server already answers while Nav2 is still activating, and goals
  // sent then are rejected.
  BT::NodeStatus onRunning() override
  {
    Pose2 r;
    // re-ask if a reply has not come back in 2 s (lost under load)
    if (pending_ && nowS(m_->node_) - asked_at_ > 2.0) {pending_ = false;}
    if (!active_ && !pending_ && state_->service_is_ready()) {
      pending_ = true;
      asked_at_ = nowS(m_->node_);
      state_->async_send_request(std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
        [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture f) {
          active_ = f.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
          pending_ = false;
        });
    }
    if (active_ && nav_->action_server_is_ready() && m_->robot(r)) {
      m_->startClock();
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}

private:
  MissionPtr m_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr state_;
  std::atomic<bool> active_{false}, pending_{false};
  double asked_at_{0};
};

class NavigateTo : public BT::StatefulActionNode
{
public:
  NavigateTo(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::StatefulActionNode(n, c), m_(m),
    client_(rclcpp_action::create_client<NavigateToPose>(m->node_, "navigate_to_pose")) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("pose", "name of pose.<name> in the mission YAML")};
  }

  BT::NodeStatus onStart() override
  {
    auto name = getInput<std::string>("pose");
    if (!name || !m_->poses_.count(name.value())) {
      RCLCPP_ERROR(m_->node_->get_logger(), "NavigateTo: unknown pose '%s'",
        name ? name.value().c_str() : "");
      return BT::NodeStatus::FAILURE;
    }
    if (!client_->action_server_is_ready()) {return BT::NodeStatus::FAILURE;}
    const Pose2 g = m_->toGlobal(m_->poses_[name.value()]);
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = m_->global_frame_;
    goal.pose.header.stamp = m_->node_->get_clock()->now();
    goal.pose.pose.position.x = g.x;
    goal.pose.pose.position.y = g.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, g.yaw);
    goal.pose.pose.orientation.x = q.x();
    goal.pose.pose.orientation.y = q.y();
    goal.pose.pose.orientation.z = q.z();
    goal.pose.pose.orientation.w = q.w();
    m_->setPhase("driving to " + name.value());
    RCLCPP_INFO(m_->node_->get_logger(), "NavigateTo %s -> (%.2f, %.2f, %.0f deg) in %s",
      name.value().c_str(), g.x, g.y, g.yaw * 180 / M_PI, m_->global_frame_.c_str());
    done_ = false;
    ok_ = false;
    rejected_at_ = -1.0;
    handle_.reset();
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
    o.goal_response_callback = [this](auto h) {
        handle_ = h;
        if (!h) {rejected_at_ = nowS(m_->node_); done_ = true; ok_ = false;}
      };
    o.result_callback = [this](const auto & r) {
        ok_ = r.code == rclcpp_action::ResultCode::SUCCEEDED;
        done_ = true;
      };
    client_->async_send_goal(goal, o);
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if (!done_) {return BT::NodeStatus::RUNNING;}
    // a rejected goal (Nav2 busy / not yet active): back off before failing,
    // so a RetryUntilSuccessful around this node does not burn its attempts
    if (!ok_ && rejected_at_ > 0 && nowS(m_->node_) - rejected_at_ < 2.0) {
      return BT::NodeStatus::RUNNING;
    }
    return ok_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
  void onHalted() override
  {
    if (handle_) {client_->async_cancel_goal(handle_);}
  }

private:
  MissionPtr m_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr handle_;
  std::atomic<bool> done_{false}, ok_{false};
  std::atomic<double> rejected_at_{-1.0};
};

class ExcavateNode : public BT::StatefulActionNode
{
public:
  ExcavateNode(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::StatefulActionNode(n, c), m_(m),
    client_(rclcpp_action::create_client<Excavate>(m->node_, "excavate")) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("mode", "dig | dump | stow"),
      BT::InputPort<double>("target_volume_cm3", 0.0, "dig: stop at this volume"),
      BT::InputPort<double>("timeout_s", 0.0, "0 = server default")};
  }
  BT::NodeStatus onStart() override
  {
    const std::string mode = getInput<std::string>("mode").value_or("dig");
    if (!client_->wait_for_action_server(2s)) {
      RCLCPP_ERROR(m_->node_->get_logger(), "Excavate: no 'excavate' action server");
      return BT::NodeStatus::FAILURE;
    }
    Excavate::Goal g;
    g.mode = mode == "dump" ? Excavate::Goal::DUMP :
      mode == "stow" ? Excavate::Goal::STOW : Excavate::Goal::DIG;
    g.target_volume_cm3 = getInput<double>("target_volume_cm3").value_or(0.0);
    g.timeout_s = getInput<double>("timeout_s").value_or(0.0);
    mode_ = mode;
    m_->setPhase(mode == "dig" ? "excavating" : mode == "dump" ? "depositing" : "stowing");
    done_ = false;
    ok_ = false;
    handle_.reset();
    rclcpp_action::Client<Excavate>::SendGoalOptions o;
    o.goal_response_callback = [this](auto h) {handle_ = h; if (!h) {done_ = true;}};
    o.result_callback = [this](const auto & r) {
        ok_ = r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result->success;
        if (ok_ && mode_ == "dump") {m_->addVolume(r.result->volume_cm3);}
        volume_ = r.result ? r.result->volume_cm3 : 0.0;
        done_ = true;
      };
    client_->async_send_goal(g, o);
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if (!done_) {return BT::NodeStatus::RUNNING;}
    RCLCPP_INFO(m_->node_->get_logger(), "Excavate %s: %s, %.0f cm3", mode_.c_str(),
      ok_ ? "ok" : "FAILED", volume_);
    return ok_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
  void onHalted() override {if (handle_) {client_->async_cancel_goal(handle_);}}

private:
  MissionPtr m_;
  rclcpp_action::Client<Excavate>::SharedPtr client_;
  rclcpp_action::ClientGoalHandle<Excavate>::SharedPtr handle_;
  std::atomic<bool> done_{false}, ok_{false};
  std::string mode_;
  double volume_{0};
};

// Precise final positioning for digging / dumping, after Nav2 has arrived
// within its (loose) goal tolerance. Two plain moves, never sideways - the
// rover's +/-90 deg modules prefer it that way (see swerve_kinematics.hpp):
//   1. spot turn to the target heading
//   2. drive straight along that heading until the along-track error is small
// Cross-track error is left alone: for a dump it moves the load along the
// zone, not out of it. Commands go to /cmd_vel_mission (twist_mux priority
// 20: above Nav2, below every human input).
class FinalApproach : public BT::StatefulActionNode
{
public:
  FinalApproach(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::StatefulActionNode(n, c), m_(m),
    pub_(m->node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_mission", 10)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("pose"),
      BT::InputPort<double>("tolerance_m", 0.05, "along-track"),
      BT::InputPort<double>("tolerance_deg", 3.0, "heading"),
      BT::InputPort<double>("timeout_s", 20.0, "")};
  }
  BT::NodeStatus onStart() override
  {
    auto name = getInput<std::string>("pose");
    if (!name || !m_->poses_.count(name.value())) {return BT::NodeStatus::FAILURE;}
    target_ = m_->toGlobal(m_->poses_[name.value()]);
    tol_m_ = getInput<double>("tolerance_m").value_or(0.05);
    tol_yaw_ = getInput<double>("tolerance_deg").value_or(3.0) * M_PI / 180.0;
    deadline_ = nowS(m_->node_) + getInput<double>("timeout_s").value_or(20.0);
    m_->setPhase("final approach to " + name.value());
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    Pose2 r;
    geometry_msgs::msg::Twist cmd;
    if (!m_->robot(r) || nowS(m_->node_) > deadline_) {
      pub_->publish(cmd);
      RCLCPP_WARN(m_->node_->get_logger(), "FinalApproach: %s",
        m_->robot(r) ? "timed out" : "no robot pose");
      return BT::NodeStatus::FAILURE;
    }
    const double dyaw = std::atan2(std::sin(target_.yaw - r.yaw), std::cos(target_.yaw - r.yaw));
    const double dx = target_.x - r.x, dy = target_.y - r.y;
    const double along = std::cos(r.yaw) * dx + std::sin(r.yaw) * dy;   // + = ahead
    if (std::abs(dyaw) > tol_yaw_) {
      cmd.angular.z = std::clamp(1.2 * dyaw, -0.3, 0.3);
      if (std::abs(cmd.angular.z) < 0.08) {cmd.angular.z = std::copysign(0.08, dyaw);}
    } else if (std::abs(along) > tol_m_) {
      cmd.linear.x = std::clamp(0.8 * along, -0.12, 0.12);
      if (std::abs(cmd.linear.x) < 0.04) {cmd.linear.x = std::copysign(0.04, along);}
      cmd.angular.z = std::clamp(1.0 * dyaw, -0.1, 0.1);
    } else {
      pub_->publish(cmd);
      RCLCPP_INFO(m_->node_->get_logger(),
        "FinalApproach: at target (along %.3f m, heading %.1f deg)", along, dyaw * 180 / M_PI);
      return BT::NodeStatus::SUCCESS;
    }
    pub_->publish(cmd);
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {pub_->publish(geometry_msgs::msg::Twist());}

private:
  MissionPtr m_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  Pose2 target_;
  double tol_m_{0.05}, tol_yaw_{0.05}, deadline_{0};
};

class RoverInZone : public BT::ConditionNode
{
public:
  RoverInZone(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::ConditionNode(n, c), m_(m) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("zone"),
      BT::InputPort<std::string>("mode", "all", "all | any | none of the footprint corners")};
  }
  BT::NodeStatus tick() override
  {
    const auto zone = getInput<std::string>("zone").value_or("");
    const auto mode = getInput<std::string>("mode").value_or("all");
    if (!m_->zones_.count(zone)) {return BT::NodeStatus::FAILURE;}
    const auto & z = m_->zones_[zone];
    std::vector<Pose2> c;
    if (!m_->footprintInArena(c)) {return BT::NodeStatus::FAILURE;}
    int in = 0;
    for (const auto & p : c) {
      in += (p.x >= z[0] && p.x <= z[1] && p.y >= z[2] && p.y <= z[3]) ? 1 : 0;
    }
    const bool ok = mode == "any" ? in > 0 : mode == "none" ? in == 0 : in == 4;
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  MissionPtr m_;
};

class TimeLeft : public BT::ConditionNode
{
public:
  TimeLeft(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::ConditionNode(n, c), m_(m) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("min_s", 120.0, "")};}
  BT::NodeStatus tick() override
  {
    return m_->timeLeft() > getInput<double>("min_s").value_or(120.0) ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  MissionPtr m_;
};

class ActivityDone : public BT::SyncActionNode
{
public:
  ActivityDone(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::SyncActionNode(n, c), m_(m) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("id"), BT::InputPort<std::string>("activity"),
      BT::InputPort<int>("points", 0, "")};
  }
  BT::NodeStatus tick() override
  {
    m_->activity(getInput<std::string>("id").value_or("?"),
      getInput<std::string>("activity").value_or(""), getInput<int>("points").value_or(0));
    return BT::NodeStatus::SUCCESS;
  }

private:
  MissionPtr m_;
};

class CycleDone : public BT::SyncActionNode
{
public:
  CycleDone(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::SyncActionNode(n, c), m_(m) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override {m_->cycleDone(); return BT::NodeStatus::SUCCESS;}

private:
  MissionPtr m_;
};

class LogNode : public BT::SyncActionNode
{
public:
  LogNode(const std::string & n, const BT::NodeConfig & c, MissionPtr m)
  : BT::SyncActionNode(n, c), m_(m) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("message")};}
  BT::NodeStatus tick() override
  {
    const auto msg = getInput<std::string>("message").value_or("");
    RCLCPP_INFO(m_->node_->get_logger(), "\033[1m[mission] %s\033[0m", msg.c_str());
    m_->setPhase(msg);
    return BT::NodeStatus::SUCCESS;
  }

private:
  MissionPtr m_;
};

// ---------------------------------------------------------------------------
// Live status publisher for bt_viewer.py
// ---------------------------------------------------------------------------
class TopicLogger : public BT::StatusChangeLogger
{
public:
  TopicLogger(const BT::Tree & tree, rclcpp::Node::SharedPtr node)
  : BT::StatusChangeLogger(tree.rootNode()), node_(node)
  {
    auto latched = rclcpp::QoS(1).transient_local();
    tree_pub_ = node->create_publisher<std_msgs::msg::String>("/mission/bt_tree", latched);
    status_pub_ = node->create_publisher<std_msgs::msg::String>("/mission/bt_status", latched);
    std::ostringstream o;
    o << "{\"nodes\":[";
    bool first = true;
    walk(tree.rootNode(), -1, o, first);
    o << "]}";
    std_msgs::msg::String m;
    m.data = o.str();
    tree_pub_->publish(m);
    timer_ = node->create_wall_timer(200ms, [this] {flush();});
  }

  void callback(BT::Duration, const BT::TreeNode & node, BT::NodeStatus,
    BT::NodeStatus status) override
  {
    std::lock_guard<std::mutex> l(m_);
    status_[node.UID()] = BT::toStr(status);
    dirty_ = true;
  }

  void flush() override
  {
    std::lock_guard<std::mutex> l(m_);
    if (!dirty_ && ++idle_ < 10) {return;}       // changes at once, otherwise every 2 s
    dirty_ = false;
    idle_ = 0;
    std::ostringstream o;
    o << "{\"status\":{";
    bool first = true;
    for (const auto & [uid, s] : status_) {
      o << (first ? "" : ",") << "\"" << uid << "\":\"" << s << "\"";
      first = false;
    }
    o << "}}";
    std_msgs::msg::String m;
    m.data = o.str();
    status_pub_->publish(m);
  }

private:
  void walk(const BT::TreeNode * n, int parent, std::ostringstream & o, bool & first)
  {
    if (!n) {return;}
    const char * kind = "action";
    switch (n->type()) {
      case BT::NodeType::CONTROL: kind = "control"; break;
      case BT::NodeType::DECORATOR: kind = "decorator"; break;
      case BT::NodeType::CONDITION: kind = "condition"; break;
      case BT::NodeType::SUBTREE: kind = "subtree"; break;
      default: break;
    }
    std::string ports;
    for (const auto & [k, v] : n->config().input_ports) {
      ports += (ports.empty() ? "" : ", ") + k + "=" + v;
    }
    o << (first ? "" : ",") << "{\"uid\":" << n->UID() << ",\"parent\":" << parent
      << ",\"name\":\"" << esc(n->name()) << "\",\"type\":\"" << esc(n->registrationName())
      << "\",\"kind\":\"" << kind << "\",\"ports\":\"" << esc(ports) << "\"}";
    first = false;
    status_[n->UID()] = "IDLE";
    if (auto c = dynamic_cast<const BT::ControlNode *>(n)) {
      for (const auto * ch : c->children()) {walk(ch, n->UID(), o, first);}
    } else if (auto d = dynamic_cast<const BT::DecoratorNode *>(n)) {
      walk(d->child(), n->UID(), o, first);
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tree_pub_, status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::map<uint16_t, std::string> status_;
  std::mutex m_;
  bool dirty_{true};
  int idle_{0};
};

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mission_bt",
      rclcpp::NodeOptions().allow_undeclared_parameters(true)
      .automatically_declare_parameters_from_overrides(true));
  auto mission = std::make_shared<Mission>(node);

  std::string xml = mission->param<std::string>("bt_xml", "");
  if (xml.empty()) {
    xml = ament_index_cpp::get_package_share_directory("arch_missions") +
      "/behavior_trees/task12_mission.xml";
  }
  const bool auto_start = mission->param<bool>("auto_start", true);
  const double tick_hz = mission->param<double>("tick_hz", 10.0);
  const int groot_port = static_cast<int>(mission->param<int64_t>("groot_port", 1667));

  BT::BehaviorTreeFactory f;
  f.registerNodeType<WaitForSystem>("WaitForSystem", mission);
  f.registerNodeType<NavigateTo>("NavigateTo", mission);
  f.registerNodeType<ExcavateNode>("Excavate", mission);
  f.registerNodeType<RoverInZone>("RoverInZone", mission);
  f.registerNodeType<FinalApproach>("FinalApproach", mission);
  f.registerNodeType<TimeLeft>("TimeLeft", mission);
  f.registerNodeType<ActivityDone>("ActivityDone", mission);
  f.registerNodeType<CycleDone>("CycleDone", mission);
  f.registerNodeType<LogNode>("Log", mission);
  f.registerBehaviorTreeFromFile(xml);
  auto tree = f.createTree("Task12");
  // blackboard values the XML refers to as {cycles} etc.
  tree.rootBlackboard()->set("cycles", static_cast<int>(mission->param<int64_t>("cycles", 3)));
  tree.rootBlackboard()->set("dig_volume_cm3", mission->param<double>("dig_volume_cm3", 2500.0));
  tree.rootBlackboard()->set("cycle_time_s", mission->param<double>("cycle_time_s", 240.0));

  TopicLogger live(tree, node);
  std::unique_ptr<BT::Groot2Publisher> groot;
  if (groot_port > 0) {groot = std::make_unique<BT::Groot2Publisher>(tree, groot_port);}
  RCLCPP_INFO(node->get_logger(), "mission tree %s loaded; live view on /mission/bt_status%s",
    xml.c_str(), groot ? ", Groot2 on port 1667" : "");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  std::atomic<bool> go{auto_start};
  auto srv = node->create_service<std_srvs::srv::Trigger>("/mission/start",
      [&go](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        go = true;
        res->success = true;
        res->message = "mission started";
      });
  if (!auto_start) {
    mission->setPhase("waiting for /mission/start");
    RCLCPP_INFO(node->get_logger(), "waiting for: ros2 service call /mission/start std_srvs/srv/Trigger");
  }

  rclcpp::WallRate rate(tick_hz);
  BT::NodeStatus st = BT::NodeStatus::RUNNING;
  while (rclcpp::ok()) {
    exec.spin_some();
    if (go && st == BT::NodeStatus::RUNNING) {
      st = tree.tickOnce();
      if (st != BT::NodeStatus::RUNNING) {
        mission->setPhase(st == BT::NodeStatus::SUCCESS ? "MISSION COMPLETE" : "MISSION FAILED");
        RCLCPP_INFO(node->get_logger(), "\033[1mmission finished: %s\033[0m", BT::toStr(st).c_str());
      }
    }
    rate.sleep();
  }
  tree.haltTree();
  rclcpp::shutdown();
  return 0;
}
