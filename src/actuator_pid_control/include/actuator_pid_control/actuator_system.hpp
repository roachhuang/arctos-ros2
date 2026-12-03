/**
 * @file actuator_system.hpp
 * @brief ros2_control SystemInterface for PID control of MKS SERVO42D / 57D servos over CAN.
 */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "actuator_pid_control/actuator_bus.hpp"

namespace actuator_pid_control
{

/**
 * @brief Exposes each servo as a joint with position/velocity interfaces.
 *
 * State interfaces (per joint): position [rad], velocity [rad/s].
 * Command interfaces (per joint): velocity and/or position; only one can be claimed
 * at a time. pid_controller claims "velocity" and closes the position (and velocity)
 * loops in ROS on top of the servo's internal speed loop. "position" sends the
 * servo's own absolute moves (0xF5) as a baseline to compare against.
 *
 * The MKS servos have no torque/current command over CAN, so there is no effort interface.
 *
 * Hardware parameters (URDF <hardware><param>):
 *   - use_mock_hardware      "true" simulates the servo (no CAN needed); default "false"
 *   - can_interface          SocketCAN device; default "can0"
 *   - reply_timeout_us       max time read() waits for encoder replies; default 3000
 *   - max_missed_reads       consecutive missed reads before read() returns ERROR; default 20
 *   - velocity_source        "encoder" (default) or "speed_register"
 *   - velocity_filter_hz     low-pass cutoff of the encoder velocity; default 30
 *   - refresh_cycles         resend an unchanged command after N cycles; default 20
 *   - release_on_deactivate  "true" disables the motors (no holding torque); default "false"
 *   - mock_velocity_time_constant, mock_speed_ratio, mock_quantize
 *
 * Joint parameters (URDF <joint><param>): can_id (required for real hardware),
 *   gear_ratio, counts_per_rev, max_velocity, max_motor_rpm, acceleration,
 *   position_offset, invert_speed_direction (see JointConfig).
 */
class ActuatorSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type = hardware_interface::return_type;

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  return_type prepare_command_mode_switch(const std::vector<std::string> & start_interfaces,
                                          const std::vector<std::string> & stop_interfaces) override;
  return_type perform_command_mode_switch(const std::vector<std::string> & start_interfaces,
                                          const std::vector<std::string> & stop_interfaces) override;

  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /** @brief Fully qualified interface names of one joint, precomputed for the RT loop. */
  struct JointInterfaces
  {
    std::string position, velocity;
  };

  /**
   * @brief Compute joint modes after a switch.
   * @return false if the switch would leave a joint with two command interfaces
   */
  bool compute_modes(const std::vector<std::string> & start_interfaces,
                     const std::vector<std::string> & stop_interfaces,
                     std::vector<CommandMode> & modes) const;

  /**
   * @brief Enforce min_position / max_position on commands_[i] in place.
   *
   * Position targets are clamped. Velocity toward a limit is reduced to what the servo
   * can still stop from in the remaining distance (from its acceleration byte), and is
   * zero at or beyond the limit. Moving back inside is always allowed.
   */
  void apply_position_limits(std::size_t i);

  /** @brief Copy feedback_ into the exported state interfaces. */
  void publish_states();

  /** @brief Read a hardware parameter with a default. */
  std::string hw_param(const std::string & key, const std::string & fallback) const;

  std::unique_ptr<ActuatorBus> bus_;
  std::vector<JointConfig> joints_;
  std::vector<JointInterfaces> names_;
  std::vector<JointFeedback> feedback_;
  std::vector<CommandMode> modes_;
  std::vector<double> commands_;
  bool use_mock_ = false;
  bool release_on_deactivate_ = false;
  int max_missed_reads_ = 20;
  int missed_reads_ = 0;
  double last_period_s_ = 0.01;  ///< Last control period, for the limit-braking margin.
};

}  // namespace actuator_pid_control
