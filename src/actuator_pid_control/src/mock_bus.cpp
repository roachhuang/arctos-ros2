/**
 * @file mock_bus.cpp
 * @brief Implementation of the simulated MKS-style servo.
 */
#include "actuator_pid_control/mock_bus.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace actuator_pid_control
{
namespace
{
constexpr double kMaxSubStep = 0.0005;
constexpr double kRadPerSecToRpm = 60.0 / (2.0 * M_PI);
}  // namespace

MockBus::MockBus(std::vector<JointConfig> joints, MockDynamics dynamics)
: joints_(std::move(joints)),
  dyn_(dynamics),
  modes_(joints_.size(), CommandMode::kNone),
  commands_(joints_.size(), std::nan("")),
  ramp_rpm_(joints_.size(), 0.0),
  motor_rpm_(joints_.size(), 0.0),
  motor_rev_(joints_.size(), 0.0)
{
}

double MockBus::acceleration_rpm_per_s(uint8_t acc)
{
  if (acc == 0)
  {
    return std::numeric_limits<double>::infinity();
  }
  return 1.0 / ((256.0 - acc) * 50e-6);
}

void MockBus::enable() { enabled_ = true; }

void MockBus::stop(bool release)
{
  std::fill(modes_.begin(), modes_.end(), CommandMode::kNone);
  if (release)
  {
    enabled_ = false;
  }
}

void MockBus::write(const std::vector<CommandMode> & modes, const std::vector<double> & values)
{
  modes_ = modes;
  commands_ = values;
}

void MockBus::step(std::size_t i, double dt)
{
  const auto & j = joints_[i];
  const double cmd = commands_[i];
  double target_rpm = 0.0;

  if (enabled_ && std::isfinite(cmd) && modes_[i] == CommandMode::kVelocity)
  {
    const double v = std::clamp(cmd, -j.max_velocity, j.max_velocity);
    target_rpm = std::clamp(v * j.gear_ratio * kRadPerSecToRpm, -j.max_motor_rpm, j.max_motor_rpm);
  }
  else if (enabled_ && std::isfinite(cmd) && modes_[i] == CommandMode::kPosition)
  {
    const double target_rev = (cmd + j.position_offset) * j.gear_ratio / (2.0 * M_PI);
    const double speed = std::min(std::abs(j.max_velocity * j.gear_ratio) * kRadPerSecToRpm,
                                  j.max_motor_rpm);
    const double err_rev = target_rev - motor_rev_[i];
    // Slow down so the move stops on target instead of overshooting the last step.
    target_rpm = std::clamp(err_rev * 60.0 / std::max(dt, 1e-6), -speed, speed);
    motor_rpm_[i] = ramp_rpm_[i] = target_rpm;
    motor_rev_[i] += target_rpm / 60.0 * dt;
    return;
  }

  if (dyn_.quantize)
  {
    target_rpm = std::round(target_rpm);
  }
  const double max_delta = acceleration_rpm_per_s(j.acceleration) * dt;
  ramp_rpm_[i] += std::clamp(target_rpm - ramp_rpm_[i], -max_delta, max_delta);
  const double achieved = ramp_rpm_[i] * dyn_.speed_ratio;
  motor_rpm_[i] += (achieved - motor_rpm_[i]) * dt / (dyn_.velocity_time_constant + dt);
  motor_rev_[i] += motor_rpm_[i] / 60.0 * dt;
}

bool MockBus::read(double period_s, std::vector<JointFeedback> & feedback)
{
  if (period_s > 0.0)
  {
    const int steps = std::max(1, static_cast<int>(std::ceil(period_s / kMaxSubStep)));
    const double dt = period_s / steps;
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
      for (int s = 0; s < steps; ++s)
      {
        step(i, dt);
      }
    }
  }
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto & j = joints_[i];
    double rev = motor_rev_[i];
    if (dyn_.quantize)
    {
      rev = std::round(rev * j.counts_per_rev) / j.counts_per_rev;
    }
    feedback[i].position = rev * 2.0 * M_PI / j.gear_ratio - j.position_offset;
    feedback[i].velocity = motor_rpm_[i] / kRadPerSecToRpm / j.gear_ratio;
  }
  return true;
}

}  // namespace actuator_pid_control
