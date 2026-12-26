// ros2_control SystemInterface for a Steadywin GIM swerve drivetrain.
//
//   steering  GIM6010-36 x4  position command (0xC2), position state
//   drive     GIM8108-9  x4  velocity command (0xC1), velocity + position state
//
// All eight actuators share one CAN bus. Every command is addressed to a single
// device id -- never the broadcast id -- because the two motor models need
// different limits and a broadcast write would put the steering gains on the
// drive motors.
//
// Threading: a dedicated rx thread drains the bus and folds replies into an
// atomic snapshot; read() copies that snapshot into the state interfaces and
// write() pushes one frame per joint. The control loop therefore never blocks
// on the bus.
#ifndef STEADYWIN_HARDWARE__STEADYWIN_SYSTEM_HPP_
#define STEADYWIN_HARDWARE__STEADYWIN_SYSTEM_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "steadywin_hardware/socketcan.hpp"
#include "steadywin_hardware/steadywin_protocol.hpp"

namespace steadywin_hardware
{

/// One actuator on the bus, with the per-joint configuration read from the URDF.
struct Actuator
{
  std::string joint;          // ros2_control joint name
  uint8_t can_id{0};
  bool is_steering{false};
  double gear_ratio{1.0};     // actuator output revs per joint rev
  bool invert{false};
  bool clamp_warned{false};   // write(): hardware steering clamp already reported
  double offset_rad{0.0};     // static trim from the URDF
  // Captured at every startup so the wheels' current position reads as zero
  // WITHOUT writing the driver's flash. 0xB1 (which does persist) stays an
  // explicit operator action - see zeroHere() vs setHome().
  std::atomic<double> zero_offset_rad{0.0};

  // live state, written by the rx thread
  std::atomic<double> position_rad{0.0};
  std::atomic<double> velocity_rads{0.0};
  std::atomic<double> iq_A{0.0};
  std::atomic<double> voltage_V{0.0};
  std::atomic<double> temperature_C{0.0};
  std::atomic<double> fault_code{0.0};
  std::atomic<double> online{0.0};
  std::atomic<int64_t> last_rx_ns{0};

  // last command written
  double command{0.0};

  // Cached interface handles. Resolved once at activation so the hot path does
  // no string-keyed map lookups: the by-name set_state()/get_command() helpers
  // hash a std::string per call, which at 8 actuators is 16 lookups every
  // control cycle for values whose location never changes.
  hardware_interface::StateInterface::SharedPtr st_pos;
  hardware_interface::StateInterface::SharedPtr st_vel;
  hardware_interface::CommandInterface::SharedPtr cmd_if;
};

class SteadywinSystem : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void rxLoop();
  bool cacheHandles();
  void pushParameters();
  void disableAll();
  int32_t radToCounts(const Actuator & a, double rad) const;
  double countsToRad(const Actuator & a, int32_t counts) const;

  void publishTelemetry();
  void pollStatus();
  void zeroHere();                      // software zero, no flash write
  void setHomeFlash();                  // 0xB1, persists in the driver
  void goHome();                        // 0xC4
  void setEstop(bool on);

  std::vector<std::unique_ptr<Actuator>> actuators_;
  std::unordered_map<uint8_t, Actuator *> by_id_;

  SocketCan can_;
  std::string can_interface_{"can0"};
  bool auto_home_{false};
  bool zero_on_activate_{true};
  double steer_max_iq_A_{5.0};
  double steer_pos_max_speed_rpm_{60.0};
  double drive_max_iq_A_{10.0};
  double drive_accel_rpm_s_{100.0};
  double rx_timeout_s_{0.5};
  double steer_limit_rad_{1.5708};

  std::thread rx_thread_;
  std::atomic<bool> running_{false};
  std::atomic<uint64_t> rx_count_{0};
  std::atomic<uint64_t> tx_errors_{0};
  std::atomic<bool> active_{false};
  std::atomic<bool> estop_{false};
  /// Set while setHomeFlash() is running. write() must not send position
  /// commands during it: 0xB1 is preceded by 0xCF to release the axis, and a
  /// 100 Hz command stream would re-enable the motor between the two, so the
  /// flash write happens on a live axis and the stored zero is whatever the
  /// wheel drifted to.
  std::atomic<bool> homing_{false};
  size_t poll_index_{0};

  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr telem_pub_;
  rclcpp::TimerBase::SharedPtr telem_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_zero_here_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_capture_zero_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_go_home_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_faults_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_push_params_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_estop_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace steadywin_hardware
#endif  // STEADYWIN_HARDWARE__STEADYWIN_SYSTEM_HPP_
