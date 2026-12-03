/**
 * @file mks_can_bus.cpp
 * @brief Implementation of MksCanBus.
 */
#include "actuator_pid_control/mks_can_bus.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace actuator_pid_control
{
namespace
{
constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kRadPerSecToRpm = 60.0 / kTwoPi;

/** @brief True if two frames carry the same id, length and payload. */
bool same_frame(const mks::Frame & a, const mks::Frame & b)
{
  return a.id == b.id && a.dlc == b.dlc && a.data == b.data;
}

/** @brief -1 when the joint's speed direction is inverted, +1 otherwise. */
double speed_sign(const JointConfig & j) { return j.invert_speed_direction ? -1.0 : 1.0; }
}  // namespace

MksCanBus::MksCanBus(std::string interface, std::vector<JointConfig> joints, int64_t reply_timeout_us,
                     VelocitySource velocity_source, double velocity_filter_hz, int refresh_cycles)
: interface_(std::move(interface)),
  joints_(std::move(joints)),
  reply_timeout_us_(reply_timeout_us),
  velocity_source_(velocity_source),
  velocity_filter_hz_(velocity_filter_hz),
  refresh_cycles_(std::max(1, refresh_cycles)),
  got_encoder_(joints_.size(), false),
  have_prev_counts_(joints_.size(), false),
  prev_counts_(joints_.size(), 0),
  prev_time_(joints_.size()),
  last_sent_(joints_.size()),
  cycles_since_send_(joints_.size(), 0)
{
}

bool MksCanBus::open()
{
  std::vector<uint32_t> ids;
  for (const auto & j : joints_)
  {
    ids.push_back(j.can_id);
  }
  return can_.open(interface_, ids, error_);
}

void MksCanBus::close() { can_.close(); }

void MksCanBus::enable()
{
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    can_.send(mks::encode_enable(joints_[i].can_id, true));
    last_sent_[i] = mks::Frame{};
  }
}

void MksCanBus::stop(bool release)
{
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto & j = joints_[i];
    can_.send(mks::encode_speed(j.can_id, 0.0, j.acceleration));
    if (release)
    {
      can_.send(mks::encode_enable(j.can_id, false));
    }
    last_sent_[i] = mks::Frame{};
  }
}

void MksCanBus::send_if_changed(std::size_t i, const mks::Frame & frame)
{
  if (!same_frame(frame, last_sent_[i]) || ++cycles_since_send_[i] >= refresh_cycles_)
  {
    if (can_.send(frame))
    {
      last_sent_[i] = frame;
    }
    cycles_since_send_[i] = 0;
  }
}

void MksCanBus::write(const std::vector<CommandMode> & modes, const std::vector<double> & values)
{
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto & j = joints_[i];
    const double v = values[i];
    if (modes[i] == CommandMode::kPosition && std::isfinite(v))
    {
      const double counts = (v + j.position_offset) * j.gear_ratio * j.counts_per_rev / kTwoPi;
      const double rpm = std::min(std::abs(j.max_velocity * j.gear_ratio) * kRadPerSecToRpm,
                                  j.max_motor_rpm);
      send_if_changed(i, mks::encode_absolute_position(j.can_id, std::llround(counts), rpm,
                                                       j.acceleration));
      continue;
    }

    double vel = 0.0;
    if (modes[i] == CommandMode::kVelocity && std::isfinite(v))
    {
      vel = std::clamp(v, -j.max_velocity, j.max_velocity);
    }
    const double rpm = std::clamp(speed_sign(j) * vel * j.gear_ratio * kRadPerSecToRpm,
                                  -j.max_motor_rpm, j.max_motor_rpm);
    send_if_changed(i, mks::encode_speed(j.can_id, rpm, j.acceleration));
  }
}

int MksCanBus::joint_index(uint32_t can_id) const
{
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    if (joints_[i].can_id == can_id)
    {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void MksCanBus::handle_frame(const mks::Frame & frame, std::vector<JointFeedback> & feedback)
{
  const int idx = joint_index(frame.id);
  if (idx < 0)
  {
    return;
  }
  const auto & j = joints_[idx];
  auto & fb = feedback[idx];

  if (const auto counts = mks::decode_encoder(frame))
  {
    const double scale = kTwoPi / (j.counts_per_rev * j.gear_ratio);
    fb.position = static_cast<double>(*counts) * scale - j.position_offset;
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - prev_time_[idx]).count();
    if (velocity_source_ == VelocitySource::kEncoder && have_prev_counts_[idx] && dt > 1e-5)
    {
      const double raw = static_cast<double>(*counts - prev_counts_[idx]) * scale / dt;
      const double alpha = velocity_filter_hz_ > 0.0
                             ? 1.0 - std::exp(-kTwoPi * velocity_filter_hz_ * dt)
                             : 1.0;
      fb.velocity += alpha * (raw - fb.velocity);
    }
    prev_counts_[idx] = *counts;
    prev_time_[idx] = now;
    have_prev_counts_[idx] = true;
    got_encoder_[idx] = true;
    return;
  }
  if (const auto rpm = mks::decode_speed(frame))
  {
    if (velocity_source_ == VelocitySource::kSpeedRegister)
    {
      fb.velocity = speed_sign(j) * static_cast<double>(*rpm) / kRadPerSecToRpm / j.gear_ratio;
    }
  }
}

bool MksCanBus::read(double /*period_s*/, std::vector<JointFeedback> & feedback)
{
  mks::Frame frame;
  while (can_.receive(frame, 0))
  {
    handle_frame(frame, feedback);
  }

  std::fill(got_encoder_.begin(), got_encoder_.end(), false);
  for (const auto & j : joints_)
  {
    can_.send(mks::make_frame(j.can_id, mks::kReadEncoder));
    if (velocity_source_ == VelocitySource::kSpeedRegister)
    {
      can_.send(mks::make_frame(j.can_id, mks::kReadSpeed));
    }
  }

  using clock = std::chrono::steady_clock;
  const auto deadline = clock::now() + std::chrono::microseconds(reply_timeout_us_);
  auto all_received = [this]() {
    return std::all_of(got_encoder_.begin(), got_encoder_.end(), [](bool b) { return b; });
  };
  while (!all_received())
  {
    const auto remaining =
      std::chrono::duration_cast<std::chrono::microseconds>(deadline - clock::now()).count();
    if (remaining <= 0 || !can_.receive(frame, remaining))
    {
      break;
    }
    handle_frame(frame, feedback);
  }
  return all_received();
}

}  // namespace actuator_pid_control
