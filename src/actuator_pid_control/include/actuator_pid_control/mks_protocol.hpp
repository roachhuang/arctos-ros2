/**
 * @file mks_protocol.hpp
 * @brief Pure encode/decode helpers for the MKS SERVO42D / SERVO57D CAN protocol.
 *
 * No ROS or socket dependencies, so it can be unit tested and reused.
 *
 * Frame format (host -> motor and motor -> host):
 *   - standard 11-bit id = motor CAN id (1..0x7FF, factory default 1)
 *   - DATA[0] = command code, DATA[1..n-2] = parameters (big-endian),
 *     DATA[n-1] = checksum = (id + DATA[0] + ... + DATA[n-2]) & 0xFF
 *   - DLC varies per command (2..8)
 *
 * The motor must be in serial-bus FOC mode (SR_vFOC, set with 0x82 or the motor
 * menu "Mode -> SR_vFOC") to accept CAN motion commands.
 *
 * To support another actuator, write an equivalent file for its protocol and a
 * matching ActuatorBus implementation (see actuator_bus.hpp).
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>

namespace actuator_pid_control::mks
{

/** @brief Encoder counts per motor revolution of the 0x31 "addition" value. */
constexpr double kCountsPerRev = 16384.0;
/** @brief Highest speed accepted by 0xF6 / 0xF5 in SR_vFOC mode [RPM]. */
constexpr int kMaxRpm = 3000;

/** @brief Command codes (DATA[0]) used by this package. */
enum Command : uint8_t
{
  kReadEncoder = 0x31,   ///< Read multi-turn encoder (int48, 16384 counts/rev).
  kReadSpeed = 0x32,     ///< Read motor speed (int16 RPM, CCW positive).
  kEnable = 0xF3,        ///< Enable (1) / disable (0) the motor.
  kAbsolutePosition = 0xF5, ///< Move to absolute axis (int24 counts) at speed/acc.
  kSpeed = 0xF6,         ///< Speed mode: direction, 12-bit RPM, acceleration.
  kEmergencyStop = 0xF7, ///< Stop immediately.
};

/** @brief Raw CAN frame: identifier, data length and payload. */
struct Frame
{
  uint32_t id = 0;
  uint8_t dlc = 0;
  std::array<uint8_t, 8> data{};
};

/** @brief Checksum of @p n bytes for a frame with identifier @p id. */
uint8_t checksum(uint32_t id, const uint8_t * data, std::size_t n);

/** @brief True if the last data byte of @p frame is a valid checksum. */
bool checksum_ok(const Frame & frame);

/** @brief Build a frame from a command, its parameters and an appended checksum. */
Frame make_frame(uint16_t id, uint8_t command, std::initializer_list<uint8_t> params = {});

/** @brief Build an enable (true) / disable (false) frame (0xF3). */
Frame encode_enable(uint16_t id, bool enable);

/**
 * @brief Build a speed-mode frame (0xF6).
 * @param rpm signed motor speed; positive = CCW (dir bit 0). Rounded to 1 RPM and
 *        clamped to +-kMaxRpm.
 * @param acc acceleration 0..255. 0 = jump to the speed immediately; otherwise the
 *        speed changes by 1 RPM every (256 - acc) * 50 us.
 */
Frame encode_speed(uint16_t id, double rpm, uint8_t acc);

/**
 * @brief Build an absolute-axis position frame (0xF5).
 * @param counts target encoder position, saturated to the signed 24-bit range
 * @param rpm    speed of the move, 0..kMaxRpm
 * @param acc    acceleration 0..255 (see encode_speed)
 */
Frame encode_absolute_position(uint16_t id, int64_t counts, double rpm, uint8_t acc);

/**
 * @brief Motor-side acceleration produced by an MKS acc byte [RPM/s].
 *
 * The speed changes by 1 RPM every (256 - acc) * 50 us; acc = 0 means no ramp
 * (returns infinity).
 */
double acceleration_rpm_per_s(uint8_t acc);

/** @brief Decode a 0x31 reply into encoder counts, or std::nullopt. */
std::optional<int64_t> decode_encoder(const Frame & frame);

/** @brief Decode a 0x32 reply into signed RPM, or std::nullopt. */
std::optional<int16_t> decode_speed(const Frame & frame);

/**
 * @brief Decode the status byte of a 3-byte reply to @p command (0xF3, 0xF5, 0xF6, ...).
 *
 * For 0xF6 / 0xF5: 0 = failed, 1 = running/started, 2 = complete, 3 = stopped by limit.
 */
std::optional<uint8_t> decode_status(const Frame & frame, uint8_t command);

}  // namespace actuator_pid_control::mks
