/**
 * @file socketcan.hpp
 * @brief Minimal non-blocking Linux SocketCAN wrapper for standard (11-bit) frames of 0..8 bytes.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "actuator_pid_control/mks_protocol.hpp"

namespace actuator_pid_control
{

/** @brief RAII owner of a raw CAN socket bound to one interface (e.g. "can0"). */
class SocketCan
{
public:
  SocketCan() = default;
  ~SocketCan();
  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;

  /**
   * @brief Open and bind the socket.
   * @param interface  network interface name, e.g. "can0"
   * @param accept_ids exact standard ids to receive; empty accepts everything
   * @param[out] error human readable reason on failure
   */
  bool open(const std::string & interface, const std::vector<uint32_t> & accept_ids,
            std::string & error);

  /** @brief Close the socket if open. */
  void close();

  /** @brief True while the socket is open. */
  bool is_open() const { return fd_ >= 0; }

  /** @brief Send one frame. Returns false if the kernel queue is full or the bus is down. */
  bool send(const mks::Frame & frame);

  /**
   * @brief Receive one frame.
   * @param timeout_us how long to wait; 0 returns immediately if nothing is queued
   * @return false on timeout or error
   */
  bool receive(mks::Frame & frame, int64_t timeout_us);

private:
  int fd_ = -1;
};

}  // namespace actuator_pid_control
