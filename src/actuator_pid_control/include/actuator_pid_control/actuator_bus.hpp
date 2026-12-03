/**
 * @file actuator_bus.hpp
 * @brief Hardware-agnostic interface between the ros2_control plugin and actuators.
 *
 * ActuatorSystem talks only to this interface in SI joint units (rad, rad/s).
 * Supporting a new actuator or protocol (another CAN servo, RS485, EtherCAT, ...)
 * means implementing ActuatorBus and adding it to ActuatorSystem::on_configure().
 */
#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace actuator_pid_control
{

/** @brief Which loop of the actuator a joint is commanded through. */
enum class CommandMode
{
  kNone,      ///< No command interface claimed; the motor is held at zero speed.
  kPosition,  ///< Actuator-internal position loop (rad). Baseline, no ROS PID.
  kVelocity,  ///< Actuator-internal speed loop (rad/s). The ROS PID loops command this.
};

/** @brief Static per-joint configuration read from the URDF <ros2_control> tag. */
struct JointConfig
{
  std::string name;
  uint16_t can_id = 1;
  /// Motor revolutions per joint revolution. Negative flips the joint direction.
  double gear_ratio = 1.0;
  double counts_per_rev = 16384.0;  ///< Encoder counts per motor revolution.
  double max_velocity = 3.0;        ///< |joint velocity| clamp [rad/s], also position-mode speed.
  double max_motor_rpm = 3000.0;    ///< |motor speed| clamp [RPM] (SR_vFOC max is 3000).
  uint8_t acceleration = 0;         ///< MKS acc byte 0..255 (0 = no ramp, best for PID).
  double position_offset = 0.0;     ///< rad, subtracted from the measured joint angle.
  /// Joint position limits [rad]. At a limit, velocity pushing further out is set to zero
  /// and position targets are clamped. Defaults are unlimited.
  double min_position = -std::numeric_limits<double>::infinity();
  double max_position = std::numeric_limits<double>::infinity();
  /// Set if a positive speed command makes the encoder count DOWN (see README "Direction check").
  bool invert_speed_direction = false;
};

/** @brief One sample of joint feedback in SI units. */
struct JointFeedback
{
  double position = 0.0;
  double velocity = 0.0;
};

/** @brief Abstract actuator transport used by ActuatorSystem. */
class ActuatorBus
{
public:
  virtual ~ActuatorBus() = default;

  /** @brief Open the transport. Called from on_configure(). */
  virtual bool open() = 0;

  /** @brief Close the transport. Called from on_cleanup(). */
  virtual void close() = 0;

  /** @brief Enable (energize) every motor. Called from on_activate(). */
  virtual void enable() = 0;

  /**
   * @brief Stop every motor. Called from on_deactivate().
   * @param release true also disables the motor (no holding torque)
   */
  virtual void stop(bool release) = 0;

  /**
   * @brief Send one command per joint.
   * @param modes   active command mode per joint
   * @param values  command per joint in SI units; NaN means "stop" (zero speed)
   */
  virtual void write(const std::vector<CommandMode> & modes, const std::vector<double> & values) = 0;

  /**
   * @brief Refresh feedback for every joint.
   * @param period_s time since the previous read, in seconds (0 on the first call)
   * @param[out] feedback one entry per joint, updated in place
   * @return false if any joint failed to answer in time (the old value is kept)
   */
  virtual bool read(double period_s, std::vector<JointFeedback> & feedback) = 0;
};

}  // namespace actuator_pid_control
