/**
 * @file mock_bus.hpp
 * @brief Simulated MKS-style servo used when use_mock_hardware is true.
 */
#pragma once

#include <vector>

#include "actuator_pid_control/actuator_bus.hpp"

namespace actuator_pid_control
{

/** @brief Behaviour of the simulated servo. */
struct MockDynamics
{
  double velocity_time_constant = 0.01;  ///< s, lag of the servo's internal speed loop.
  /// Achieved / commanded speed in steady state. Below 1 models load; the ROS PID I-term has to correct it.
  double speed_ratio = 1.0;
  bool quantize = true;  ///< Quantize commands to 1 RPM and feedback to encoder counts.
};

/**
 * @brief Velocity-commanded servo model, matching the MKS SERVO42D / 57D in SR_vFOC mode.
 *
 * Velocity mode: the commanded motor speed is rounded to 1 RPM, ramped by the MKS
 * acceleration byte, then passed through a first-order lag and the speed ratio.
 * Position mode: the motor moves to the target at the position-mode speed.
 * Position feedback is rounded to whole encoder counts.
 */
class MockBus : public ActuatorBus
{
public:
  MockBus(std::vector<JointConfig> joints, MockDynamics dynamics);

  bool open() override { return true; }
  void close() override {}
  void enable() override;
  void stop(bool release) override;
  void write(const std::vector<CommandMode> & modes, const std::vector<double> & values) override;
  bool read(double period_s, std::vector<JointFeedback> & feedback) override;

  /** @brief Rate limit in motor RPM per second for an MKS acc byte (0 = unlimited). */
  static double acceleration_rpm_per_s(uint8_t acc);

private:
  /** @brief Advance joint @p i by @p dt seconds. */
  void step(std::size_t i, double dt);

  std::vector<JointConfig> joints_;
  MockDynamics dyn_;
  std::vector<CommandMode> modes_;
  std::vector<double> commands_;
  std::vector<double> ramp_rpm_;   ///< Speed after the acceleration ramp.
  std::vector<double> motor_rpm_;  ///< Actual motor speed after the internal loop lag.
  std::vector<double> motor_rev_;  ///< Motor position in revolutions.
  bool enabled_ = false;
};

}  // namespace actuator_pid_control
