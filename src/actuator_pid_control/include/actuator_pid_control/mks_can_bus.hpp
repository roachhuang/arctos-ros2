/**
 * @file mks_can_bus.hpp
 * @brief ActuatorBus implementation for MKS SERVO42D / SERVO57D closed-loop steppers over SocketCAN.
 */
#pragma once

#include <chrono>
#include <string>
#include <vector>

#include "actuator_pid_control/actuator_bus.hpp"
#include "actuator_pid_control/socketcan.hpp"

namespace actuator_pid_control
{

/** @brief How joint velocity feedback is obtained. */
enum class VelocitySource
{
  kEncoder,        ///< Differentiate the 0x31 encoder and low-pass filter it (no extra traffic).
  kSpeedRegister,  ///< Query 0x32 (1 RPM resolution at the motor) every cycle.
};

/**
 * @brief Drives one or more MKS SERVO42D / 57D motors on a single CAN bus.
 *
 * Every cycle:
 *  - write(): a 0xF6 speed frame (velocity mode) or 0xF5 absolute-axis frame
 *    (position mode) per joint. It is sent only when the encoded command changes,
 *    or every refresh_cycles cycles, because the MKS answers each one and the
 *    1 RPM resolution makes most consecutive PID outputs identical.
 *  - read(): drains pending replies, sends 0x31 (and 0x32 if selected) to every
 *    joint, and waits up to reply_timeout_us for the encoder replies.
 */
class MksCanBus : public ActuatorBus
{
public:
  /**
   * @param interface         SocketCAN interface, e.g. "can0"
   * @param joints            per-joint configuration
   * @param reply_timeout_us  total time read() may block waiting for replies
   * @param velocity_source   where velocity feedback comes from
   * @param velocity_filter_hz low-pass cutoff for the encoder-derived velocity
   * @param refresh_cycles    resend an unchanged command after this many cycles
   */
  MksCanBus(std::string interface, std::vector<JointConfig> joints, int64_t reply_timeout_us,
            VelocitySource velocity_source, double velocity_filter_hz, int refresh_cycles);

  bool open() override;
  void close() override;
  void enable() override;
  void stop(bool release) override;
  void write(const std::vector<CommandMode> & modes, const std::vector<double> & values) override;
  bool read(double period_s, std::vector<JointFeedback> & feedback) override;

  /** @brief Reason for the last open() failure. */
  const std::string & last_error() const { return error_; }

private:
  /** @brief Map a reply CAN id to its joint index, or -1 if unknown. */
  int joint_index(uint32_t can_id) const;

  /**
   * @brief Apply one received frame; sets got_encoder_[i] for 0x31 replies.
   *
   * Encoder velocity uses the time between consecutive encoder replies, so late or
   * missed replies do not distort the derivative.
   */
  void handle_frame(const mks::Frame & frame, std::vector<JointFeedback> & feedback);

  /** @brief Send @p frame for joint @p i unless it equals the last one and no refresh is due. */
  void send_if_changed(std::size_t i, const mks::Frame & frame);

  std::string interface_;
  std::vector<JointConfig> joints_;
  int64_t reply_timeout_us_;
  VelocitySource velocity_source_;
  double velocity_filter_hz_;
  int refresh_cycles_;
  SocketCan can_;
  std::string error_;

  std::vector<bool> got_encoder_;
  std::vector<bool> have_prev_counts_;
  std::vector<int64_t> prev_counts_;
  std::vector<std::chrono::steady_clock::time_point> prev_time_;
  std::vector<mks::Frame> last_sent_;
  std::vector<int> cycles_since_send_;
};

}  // namespace actuator_pid_control
