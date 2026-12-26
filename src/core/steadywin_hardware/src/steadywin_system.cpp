#include "steadywin_hardware/steadywin_system.hpp"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace steadywin_hardware
{

namespace
{
constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kRpmToRadS = kTwoPi / 60.0;
constexpr double kRadSToRpm = 60.0 / kTwoPi;

double paramOr(
  const std::unordered_map<std::string, std::string> & p, const std::string & key, double def)
{
  auto it = p.find(key);
  if (it == p.end()) {return def;}
  try {return std::stod(it->second);} catch (...) {return def;}
}

bool boolOr(
  const std::unordered_map<std::string, std::string> & p, const std::string & key, bool def)
{
  auto it = p.find(key);
  if (it == p.end()) {return def;}
  const std::string & v = it->second;
  return v == "true" || v == "True" || v == "1";
}
}  // namespace

hardware_interface::CallbackReturn SteadywinSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto & hw = info_.hardware_parameters;
  can_interface_ = hw.count("can_interface") ? hw.at("can_interface") : "can0";
  auto_home_ = boolOr(hw, "auto_home", false);
  zero_on_activate_ = boolOr(hw, "zero_on_activate", true);
  steer_max_iq_A_ = paramOr(hw, "steer_max_iq_A", 5.0);
  steer_pos_max_speed_rpm_ = paramOr(hw, "steer_pos_max_speed_rpm", 60.0);
  drive_max_iq_A_ = paramOr(hw, "drive_max_iq_A", 10.0);
  drive_accel_rpm_s_ = paramOr(hw, "drive_accel_rpm_s", 100.0);
  rx_timeout_s_ = paramOr(hw, "rx_timeout_s", 0.5);
  // LAST LINE of steering protection: no command from any controller (swerve,
  // manual_steer, the GUI's joint path) reaches a steering driver outside
  // +/- steer_limit_rad. Default = the URDF / mechanical +/-90 deg.
  steer_limit_rad_ = paramOr(hw, "steer_limit_rad", 1.5708);

  for (const auto & joint : info_.joints) {
    auto a = std::make_unique<Actuator>();
    a->joint = joint.name;
    const auto & jp = joint.parameters;

    if (!jp.count("can_id")) {
      RCLCPP_FATAL(
        get_logger(), "joint '%s' has no <param name=\"can_id\">", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    a->can_id = static_cast<uint8_t>(std::stoi(jp.at("can_id")));
    a->gear_ratio = paramOr(jp, "gear_ratio", 1.0);
    a->invert = boolOr(jp, "invert", false);
    a->offset_rad = paramOr(jp, "offset_rad", 0.0);

    // A joint is steering if it commands position, drive if it commands
    // velocity. Deriving it from the URDF rather than the name means the
    // naming convention is free to change.
    bool has_pos_cmd = false, has_vel_cmd = false;
    for (const auto & ci : joint.command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_POSITION) {has_pos_cmd = true;}
      if (ci.name == hardware_interface::HW_IF_VELOCITY) {has_vel_cmd = true;}
    }
    if (has_pos_cmd == has_vel_cmd) {
      RCLCPP_FATAL(
        get_logger(),
        "joint '%s' must command exactly one of position (steering) or velocity (drive)",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    a->is_steering = has_pos_cmd;

    if (by_id_.count(a->can_id)) {
      RCLCPP_FATAL(
        get_logger(), "CAN id %u is used by both '%s' and '%s'",
        a->can_id, by_id_[a->can_id]->joint.c_str(), a->joint.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    by_id_[a->can_id] = a.get();
    RCLCPP_INFO(
      get_logger(), "joint '%s' -> CAN id %u (%s, gear %.3f%s)",
      a->joint.c_str(), a->can_id, a->is_steering ? "steering" : "drive",
      a->gear_ratio, a->invert ? ", inverted" : "");
    actuators_.push_back(std::move(a));
  }

  if (actuators_.empty()) {
    RCLCPP_FATAL(get_logger(), "no joints declared");
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SteadywinSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::string err;
  if (!can_.open(can_interface_, err)) {
    RCLCPP_FATAL(get_logger(), "cannot open CAN '%s': %s", can_interface_.c_str(), err.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  running_ = true;
  rx_thread_ = std::thread(&SteadywinSystem::rxLoop, this);

  for (auto & a : actuators_) {
    can_.send(encRead(a->can_id, kClearFaults));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  pushParameters();

  if (auto_home_) {
    // 0xB1 stores the CURRENT position as zero, in the driver's flash. Only
    // meaningful if the wheels are already aligned straight ahead.
    for (auto & a : actuators_) {
      if (!a->is_steering) {continue;}
      can_.send(encRead(a->can_id, kSetHome));
      std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }
    RCLCPP_WARN(get_logger(), "auto_home: current steering positions stored as zero (0xB1)");
  }
  // The hardware component owns a node, so the operator verbs that have no
  // natural home in a command interface live here as services rather than
  // being smuggled through a controller.
  auto node = get_node();
  if (node) {
    telem_pub_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "~/telemetry", rclcpp::QoS(5));
    telem_timer_ = node->create_wall_timer(
      std::chrono::milliseconds(100), [this]() {publishTelemetry();});

    auto trig = [node](const char * name, auto fn) {
        return node->create_service<std_srvs::srv::Trigger>(
          name,
          [fn](const std_srvs::srv::Trigger::Request::SharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr res) {
            fn();
            res->success = true;
          });
      };
    srv_zero_here_ = trig("~/zero_here", [this]() {zeroHere();});
    srv_capture_zero_ = trig("~/capture_zero", [this]() {setHomeFlash();});
    srv_go_home_ = trig("~/go_home", [this]() {goHome();});
    srv_clear_faults_ = trig("~/clear_faults", [this]() {
        for (auto & a : actuators_) {can_.send(encRead(a->can_id, kClearFaults));}
      });
    srv_push_params_ = trig("~/push_params", [this]() {pushParameters();});
    // Every volatile driver parameter is a ROS parameter here, so the GUI, the
    // command line and a launch file all tune through one mechanism:
    //   ros2 param set /<hw_node> steer.pos_kp 25.0
    // A value of 0 for a gain means "leave whatever the driver already has",
    // which matters because the driver ships with sane gains and blindly
    // writing 0 would make the axis limp.
    auto dbl = [node](const std::string & name, double def) {
        return node->has_parameter(name) ? node->get_parameter(name).as_double()
               : node->declare_parameter<double>(name, def);
      };
    dbl("steer.max_iq_A", steer_max_iq_A_);
    dbl("steer.pos_max_speed_rpm", steer_pos_max_speed_rpm_);
    dbl("steer.pos_kp", 0.0);
    dbl("steer.pos_ki", 0.0);
    dbl("steer.spd_kp", 0.0);
    dbl("steer.spd_ki", 0.0);
    dbl("drive.max_iq_A", drive_max_iq_A_);
    dbl("drive.accel_rpm_s", drive_accel_rpm_s_);
    dbl("drive.spd_kp", 0.0);
    dbl("drive.spd_ki", 0.0);
    dbl("drive.max_speed_rpm", 200.0);

    param_cb_ = node->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        for (const auto & prm : ps) {
          const std::string & k = prm.get_name();
          if (k.rfind("steer.", 0) != 0 && k.rfind("drive.", 0) != 0) {continue;}
          if (prm.as_double() < 0.0) {
            r.successful = false;
            r.reason = k + " must not be negative";
            return r;
          }
          if (k == "steer.max_iq_A") {steer_max_iq_A_ = prm.as_double();}
          else if (k == "steer.pos_max_speed_rpm") {
            steer_pos_max_speed_rpm_ = prm.as_double();
          } else if (k == "drive.max_iq_A") {drive_max_iq_A_ = prm.as_double();}
          else if (k == "drive.accel_rpm_s") {drive_accel_rpm_s_ = prm.as_double();}
        }
        return r;
      });

    srv_estop_ = node->create_service<std_srvs::srv::SetBool>(
      "~/estop",
      [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
      std_srvs::srv::SetBool::Response::SharedPtr res) {
        setEstop(req->data);
        res->success = true;
        res->message = req->data ? "e-stop latched" : "e-stop cleared";
      });
  }

  RCLCPP_INFO(get_logger(), "CAN up on %s, %zu actuators", can_interface_.c_str(),
    actuators_.size());
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool SteadywinSystem::cacheHandles()
{
  try {
    for (auto & a : actuators_) {
      const std::string pos = a->joint + "/" + hardware_interface::HW_IF_POSITION;
      const std::string vel = a->joint + "/" + hardware_interface::HW_IF_VELOCITY;
      if (a->is_steering) {
        a->st_pos = get_state_interface_handle(pos);
        a->cmd_if = get_command_interface_handle(pos);
      } else {
        a->st_vel = get_state_interface_handle(vel);
        a->st_pos = get_state_interface_handle(pos);
        a->cmd_if = get_command_interface_handle(vel);
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "cannot resolve interface handles: %s", e.what());
    return false;
  }
  return true;
}

hardware_interface::CallbackReturn SteadywinSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!cacheHandles()) {return hardware_interface::CallbackReturn::ERROR;}

  // Let a few replies arrive so position_rad reflects reality. ALWAYS, not
  // only for zero_on_activate: the commands below are seeded from
  // position_rad, and seeding from a not-yet-read 0 would swing every
  // steering wheel to 0 deg the moment the hardware activates.
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  for (auto & a : actuators_) {
    if (a->is_steering) {can_.send(encRead(a->can_id, kReadAngle));}
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  // zero_on_activate: take the current steering position as zero, in
  // software -- every startup the wheels read 0 deg wherever they stand.
  if (zero_on_activate_) {
    zeroHere();
  }

  // Seed every command from the measured state, so activation cannot cause a
  // jump: a steering joint holds where it is, a drive joint stays stopped.
  for (auto & a : actuators_) {
    a->command = a->is_steering ? a->position_rad.load() : 0.0;
    set_command(a->cmd_if, a->command, false);
  }
  active_ = true;
  RCLCPP_INFO(get_logger(), "activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SteadywinSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  disableAll();
  RCLCPP_INFO(get_logger(), "deactivated, motors released (0xCF)");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SteadywinSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (running_.exchange(false)) {
    if (rx_thread_.joinable()) {rx_thread_.join();}
  }
  disableAll();
  RCLCPP_INFO(
    get_logger(), "cleanup: %lu frames received, %lu tx errors",
    static_cast<unsigned long>(rx_count_.load()),
    static_cast<unsigned long>(tx_errors_.load()));
  return hardware_interface::CallbackReturn::SUCCESS;
}


void SteadywinSystem::zeroHere()
{
  // SOFTWARE zero: whatever the steering is reading right now becomes 0 rad,
  // by folding it into an offset. Deliberately NOT 0xB1.
  //
  // 0xB1 writes the driver's FLASH. Doing that on every boot, which is what
  // "zero the steering at startup" naively implies, spends a finite erase
  // budget on something that does not need to persist. This achieves the same
  // reading with no wear, and survives exactly as long as it should - until
  // the next start.
  for (auto & a : actuators_) {
    if (!a->is_steering) {continue;}
    a->zero_offset_rad.store(a->zero_offset_rad.load() + a->position_rad.load());
    a->position_rad.store(0.0);
    if (a->cmd_if) {set_command(a->cmd_if, 0.0, false);}
  }
  RCLCPP_INFO(get_logger(), "software zero captured: steering now reads 0 rad");
}

void SteadywinSystem::setHomeFlash()
{
  // Only with the motors RELEASED. Re-zeroing while an active controller is
  // commanding the steering makes its next command "old angle, measured from
  // the new zero" - on 2026-10-01 that drove FL to 1.58 rad, past its stop.
  if (!estop_.load()) {
    RCLCPP_ERROR(get_logger(), "capture_zero REFUSED: the motors are live. Disable the rover "
                 "(release) first, align the wheels straight, then Set Home.");
    return;
  }
  for (auto & a : actuators_) {
    if (a->is_steering) {
      RCLCPP_WARN(get_logger(), "capture_zero: %s was at %.3f rad (%.1f deg) - that becomes 0",
                  a->joint.c_str(), a->position_rad.load(), a->position_rad.load() * 180.0 / M_PI);
    }
  }
  // Hold off write() for the duration, or the command stream re-enables the
  // axis between the 0xCF and the 0xB1.
  homing_.store(true);
  struct Clear
  {
    std::atomic<bool> & f;
    ~Clear() {f.store(false);}
  } clear{homing_};

  // 0xB1: persists in the driver, survives a power cycle. An explicit operator
  // action, because it costs a flash erase.
  for (auto & a : actuators_) {
    if (!a->is_steering) {continue;}
    can_.send(encRead(a->can_id, kDisable));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  for (auto & a : actuators_) {
    if (!a->is_steering) {continue;}
    can_.send(encRead(a->can_id, kSetHome));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));  // 0xB1 takes ~35 ms
    a->zero_offset_rad.store(0.0);
    a->position_rad.store(0.0);
    if (a->cmd_if) {set_command(a->cmd_if, 0.0, false);}
  }
  RCLCPP_WARN(get_logger(), "0xB1 sent: current steering position written to driver flash");
}

void SteadywinSystem::goHome()
{
  for (auto & a : actuators_) {
    if (a->is_steering) {can_.send(encRead(a->can_id, kGoHome));}
  }
  RCLCPP_INFO(get_logger(), "steering -> stored home (0xC4)");
}

void SteadywinSystem::setEstop(bool on)
{
  estop_.store(on);
  if (on) {
    disableAll();
    RCLCPP_ERROR(get_logger(), "E-STOP LATCHED: all motors released (0xCF)");
  } else {
    RCLCPP_WARN(get_logger(), "E-stop cleared; motors re-engage on the next write()");
  }
}

void SteadywinSystem::pollStatus()
{
  // Round-robin one 0xAE per control cycle. At 100 Hz with eight actuators
  // that is 12.5 Hz of voltage/current/temperature/fault per motor, which is
  // plenty for a UI and costs one frame of bus time per cycle.
  if (actuators_.empty()) {return;}
  poll_index_ = (poll_index_ + 1) % actuators_.size();
  can_.send(encRead(actuators_[poll_index_]->can_id, kReadStatus));
}

void SteadywinSystem::publishTelemetry()
{
  if (!telem_pub_) {return;}
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = get_clock()->now();
  for (auto & a : actuators_) {
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = a->joint;
    st.hardware_id = std::to_string(a->can_id);
    const int fault = static_cast<int>(a->fault_code.load());
    const bool online = a->online.load() > 0.5;
    if (!online) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
      st.message = "no reply";
    } else if (fault) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      std::string names;
      for (const auto & f : faultNames(fault)) {names += (names.empty() ? "" : ",") + f;}
      st.message = names;
    } else {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = estop_.load() ? "e-stop" : "ok";
    }
    auto kv = [&st](const std::string & k, double v) {
        diagnostic_msgs::msg::KeyValue p;
        p.key = k;
        p.value = std::to_string(v);
        st.values.push_back(p);
      };
    kv("can_id", a->can_id);
    kv("is_steering", a->is_steering ? 1.0 : 0.0);
    kv("position_rad", a->position_rad.load());
    kv("velocity_rads", a->velocity_rads.load());
    kv("command", a->command);
    kv("current_A", a->iq_A.load());
    kv("voltage_V", a->voltage_V.load());
    kv("temperature_C", a->temperature_C.load());
    kv("fault_code", fault);
    kv("online", online ? 1.0 : 0.0);
    kv("zero_offset_rad", a->zero_offset_rad.load());
    msg.status.push_back(st);
  }
  telem_pub_->publish(msg);
}

void SteadywinSystem::disableAll()
{
  for (auto & a : actuators_) {can_.send(encRead(a->can_id, kDisable));}
}

void SteadywinSystem::pushParameters()
{
  auto node = get_node();
  auto gain = [&](const std::string & name) -> double {
      if (!node || !node->has_parameter(name)) {return 0.0;}
      return node->get_parameter(name).as_double();
    };
  const double s_pkp = gain("steer.pos_kp"), s_pki = gain("steer.pos_ki");
  const double s_skp = gain("steer.spd_kp"), s_ski = gain("steer.spd_ki");
  const double d_skp = gain("drive.spd_kp"), d_ski = gain("drive.spd_ki");

  // Only the home offset (0xB1) is persisted by the driver. Every other
  // parameter is volatile, so it is re-pushed on every connect -- per device
  // id, never broadcast.
  for (auto & a : actuators_) {
    if (a->is_steering) {
      can_.send(encMaxIq(a->can_id, steer_max_iq_A_));
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
      can_.send(encMaxSpeedPos(a->can_id, steer_pos_max_speed_rpm_));
    } else {
      can_.send(encMaxIq(a->can_id, drive_max_iq_A_));
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
      can_.send(encAccel(a->can_id, drive_accel_rpm_s_));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(4));

    // 0 means "keep the driver's own value": writing a zero gain would make
    // the axis limp, and the shipped gains are usually sane.
    const std::pair<uint8_t, double> gains[] = {
      {kPosKp, a->is_steering ? s_pkp : 0.0},
      {kPosKi, a->is_steering ? s_pki : 0.0},
      {kSpdKp, a->is_steering ? s_skp : d_skp},
      {kSpdKi, a->is_steering ? s_ski : d_ski},
    };
    for (const auto & [cmd, val] : gains) {
      if (val > 0.0) {
        can_.send(encGain(a->can_id, cmd, static_cast<float>(val)));
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
      }
    }
  }
}

int32_t SteadywinSystem::radToCounts(const Actuator & a, double rad) const
{
  double v = rad + a.offset_rad + a.zero_offset_rad.load();
  if (a.invert) {v = -v;}
  return static_cast<int32_t>(std::lround(v / kTwoPi * kCountsPerRev * a.gear_ratio));
}

double SteadywinSystem::countsToRad(const Actuator & a, int32_t counts) const
{
  double v = static_cast<double>(counts) / kCountsPerRev * kTwoPi / a.gear_ratio;
  if (a.invert) {v = -v;}
  return v - a.offset_rad - a.zero_offset_rad.load();
}

void SteadywinSystem::rxLoop()
{
  Frame f;
  while (running_.load()) {
    if (!can_.recv(f)) {continue;}                 // timeout or error frame
    if (f.id & kTxIdFlag) {continue;}              // our own master traffic echoed
    auto it = by_id_.find(static_cast<uint8_t>(f.id));
    if (it == by_id_.end()) {continue;}
    auto rep = decode(static_cast<uint8_t>(f.id), f.data.data(), f.dlc);
    if (!rep) {continue;}
    Actuator * a = it->second;
    rx_count_++;
    a->last_rx_ns.store(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
    a->online.store(1.0);

    if (rep->speed_rpm) {
      double rads = *rep->speed_rpm * kRpmToRadS / a->gear_ratio;
      if (a->invert) {rads = -rads;}
      a->velocity_rads.store(rads);
    }
    if (rep->multiturn_counts) {a->position_rad.store(countsToRad(*a, *rep->multiturn_counts));}
    if (rep->iq_A) {a->iq_A.store(*rep->iq_A);}
    if (rep->voltage_V) {a->voltage_V.store(*rep->voltage_V);}
    if (rep->temperature_C) {a->temperature_C.store(*rep->temperature_C);}
    if (rep->fault_code) {a->fault_code.store(*rep->fault_code);}
  }
}

hardware_interface::return_type SteadywinSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  const int64_t timeout_ns = static_cast<int64_t>(rx_timeout_s_ * 1e9);

  for (auto & a : actuators_) {
    const int64_t last = a->last_rx_ns.load();
    if (last != 0 && (now_ns - last) > timeout_ns) {a->online.store(0.0);}

    set_state(a->st_pos, a->position_rad.load(), false);
    if (!a->is_steering) {set_state(a->st_vel, a->velocity_rads.load(), false);}
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SteadywinSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_.load()) {return hardware_interface::return_type::OK;}
  if (estop_.load()) {
    // Keep asserting the release: a driver that reboots mid-estop must not
    // come back enabled. Keep polling too, so a released motor still reports
    // (and never looks "off the bus" - which made the GUI auto-recover and
    // re-home the steering at whatever angle it was sitting).
    disableAll();
    pollStatus();
    return hardware_interface::return_type::OK;
  }
  if (homing_.load()) {
    // A flash write (0xB1) is in progress and needs the axis released.
    return hardware_interface::return_type::OK;
  }
  pollStatus();

  for (auto & a : actuators_) {
    double cmd = 0.0;
    if (!get_command(a->cmd_if, cmd, false) || !std::isfinite(cmd)) {continue;}
    a->command = cmd;
    if (a->is_steering) {
      if (std::abs(cmd) > steer_limit_rad_) {
        if (!a->clamp_warned) {
          RCLCPP_ERROR(get_logger(), "%s: steering command %.3f rad is outside +/-%.3f - CLAMPED "
                       "(hardware limit)", a->joint.c_str(), cmd, steer_limit_rad_);
          a->clamp_warned = true;
        }
        cmd = std::clamp(cmd, -steer_limit_rad_, steer_limit_rad_);
      } else {
        a->clamp_warned = false;
      }
      if (!can_.send(encPosCounts(a->can_id, radToCounts(*a, cmd)))) {tx_errors_++;}
    } else {
      double rpm = cmd * kRadSToRpm * a->gear_ratio;
      if (a->invert) {rpm = -rpm;}
      if (!can_.send(encSpeedRpm(a->can_id, rpm))) {tx_errors_++;}
    }
  }
  return hardware_interface::return_type::OK;
}

}  // namespace steadywin_hardware

PLUGINLIB_EXPORT_CLASS(
  steadywin_hardware::SteadywinSystem, hardware_interface::SystemInterface)
