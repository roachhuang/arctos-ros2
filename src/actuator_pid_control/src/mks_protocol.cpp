/**
 * @file mks_protocol.cpp
 * @brief Implementation of the MKS SERVO42D / 57D frame encoders and decoders.
 */
#include "actuator_pid_control/mks_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace actuator_pid_control::mks
{
namespace
{
constexpr int64_t kInt24Max = (1 << 23) - 1;
constexpr int64_t kInt24Min = -(1 << 23);

/** @brief Round a finite value to an integer and clamp it to [lo, hi]; NaN gives 0. */
int64_t round_clamp(double value, int64_t lo, int64_t hi)
{
  if (!std::isfinite(value))
  {
    return 0;
  }
  return std::clamp(static_cast<int64_t>(std::llround(std::clamp(value, -9.0e18, 9.0e18))), lo, hi);
}
}  // namespace

uint8_t checksum(uint32_t id, const uint8_t * data, std::size_t n)
{
  uint32_t sum = id & 0x7FF;
  for (std::size_t i = 0; i < n; ++i)
  {
    sum += data[i];
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

bool checksum_ok(const Frame & frame)
{
  if (frame.dlc < 2 || frame.dlc > 8)
  {
    return false;
  }
  return checksum(frame.id, frame.data.data(), frame.dlc - 1u) == frame.data[frame.dlc - 1u];
}

Frame make_frame(uint16_t id, uint8_t command, std::initializer_list<uint8_t> params)
{
  Frame f;
  f.id = id & 0x7FF;
  f.data[0] = command;
  std::size_t n = 1;
  for (const uint8_t p : params)
  {
    if (n >= 7)
    {
      break;
    }
    f.data[n++] = p;
  }
  f.data[n] = checksum(f.id, f.data.data(), n);
  f.dlc = static_cast<uint8_t>(n + 1);
  return f;
}

Frame encode_enable(uint16_t id, bool enable)
{
  return make_frame(id, kEnable, {static_cast<uint8_t>(enable ? 1 : 0)});
}

Frame encode_speed(uint16_t id, double rpm, uint8_t acc)
{
  const int64_t signed_rpm = round_clamp(rpm, -kMaxRpm, kMaxRpm);
  const uint16_t speed = static_cast<uint16_t>(signed_rpm < 0 ? -signed_rpm : signed_rpm);
  const uint8_t dir = signed_rpm < 0 ? 0x80 : 0x00;
  return make_frame(id, kSpeed,
                    {static_cast<uint8_t>(dir | ((speed >> 8) & 0x0F)),
                     static_cast<uint8_t>(speed & 0xFF), acc});
}

Frame encode_absolute_position(uint16_t id, int64_t counts, double rpm, uint8_t acc)
{
  const uint16_t speed = static_cast<uint16_t>(round_clamp(std::abs(rpm), 0, kMaxRpm));
  const auto axis = static_cast<uint32_t>(std::clamp(counts, kInt24Min, kInt24Max));
  return make_frame(id, kAbsolutePosition,
                    {static_cast<uint8_t>(speed >> 8), static_cast<uint8_t>(speed & 0xFF), acc,
                     static_cast<uint8_t>((axis >> 16) & 0xFF),
                     static_cast<uint8_t>((axis >> 8) & 0xFF), static_cast<uint8_t>(axis & 0xFF)});
}

double acceleration_rpm_per_s(uint8_t acc)
{
  if (acc == 0)
  {
    return std::numeric_limits<double>::infinity();
  }
  return 1.0 / ((256.0 - acc) * 50e-6);
}

std::optional<int64_t> decode_encoder(const Frame & frame)
{
  if (frame.dlc != 8 || frame.data[0] != kReadEncoder || !checksum_ok(frame))
  {
    return std::nullopt;
  }
  uint64_t raw = 0;
  for (std::size_t i = 1; i <= 6; ++i)
  {
    raw = (raw << 8) | frame.data[i];
  }
  if (raw & 0x0000800000000000ULL)
  {
    raw |= 0xFFFF000000000000ULL;
  }
  return static_cast<int64_t>(raw);
}

std::optional<int16_t> decode_speed(const Frame & frame)
{
  if (frame.dlc != 4 || frame.data[0] != kReadSpeed || !checksum_ok(frame))
  {
    return std::nullopt;
  }
  return static_cast<int16_t>(static_cast<uint16_t>(frame.data[1]) << 8 | frame.data[2]);
}

std::optional<uint8_t> decode_status(const Frame & frame, uint8_t command)
{
  if (frame.dlc != 3 || frame.data[0] != command || !checksum_ok(frame))
  {
    return std::nullopt;
  }
  return frame.data[1];
}

}  // namespace actuator_pid_control::mks
