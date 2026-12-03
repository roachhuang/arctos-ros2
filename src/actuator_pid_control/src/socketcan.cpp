/**
 * @file socketcan.cpp
 * @brief Implementation of the SocketCan wrapper.
 */
#include "actuator_pid_control/socketcan.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace actuator_pid_control
{

SocketCan::~SocketCan() { close(); }

bool SocketCan::open(const std::string & interface, const std::vector<uint32_t> & accept_ids,
                     std::string & error)
{
  close();
  if (interface.size() >= IFNAMSIZ)
  {
    error = "interface name too long: " + interface;
    return false;
  }

  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0)
  {
    error = std::string("socket(): ") + std::strerror(errno);
    return false;
  }

  ifreq ifr{};
  std::strncpy(ifr.ifr_name, interface.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0)
  {
    error = "unknown CAN interface '" + interface + "': " + std::strerror(errno);
    close();
    return false;
  }

  if (!accept_ids.empty())
  {
    std::vector<can_filter> filters(accept_ids.size());
    for (std::size_t i = 0; i < accept_ids.size(); ++i)
    {
      filters[i].can_id = accept_ids[i];
      filters[i].can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
    }
    ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                 static_cast<socklen_t>(filters.size() * sizeof(can_filter)));
  }

  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
  {
    error = std::string("bind(): ") + std::strerror(errno);
    close();
    return false;
  }

  ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK);
  return true;
}

void SocketCan::close()
{
  if (fd_ >= 0)
  {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SocketCan::send(const mks::Frame & frame)
{
  if (fd_ < 0)
  {
    return false;
  }
  can_frame tx{};
  tx.can_id = frame.id & CAN_SFF_MASK;
  tx.can_dlc = frame.dlc > 8 ? 8 : frame.dlc;
  std::memcpy(tx.data, frame.data.data(), tx.can_dlc);
  return ::write(fd_, &tx, sizeof(tx)) == static_cast<ssize_t>(sizeof(tx));
}

bool SocketCan::receive(mks::Frame & frame, int64_t timeout_us)
{
  if (fd_ < 0)
  {
    return false;
  }
  can_frame rx{};
  ssize_t n = ::read(fd_, &rx, sizeof(rx));
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && timeout_us > 0)
  {
    pollfd pfd{fd_, POLLIN, 0};
    const int timeout_ms = static_cast<int>((timeout_us + 999) / 1000);
    if (::poll(&pfd, 1, timeout_ms) <= 0)
    {
      return false;
    }
    n = ::read(fd_, &rx, sizeof(rx));
  }
  if (n != static_cast<ssize_t>(sizeof(rx)) || rx.can_dlc > 8)
  {
    return false;
  }
  frame.id = rx.can_id & CAN_SFF_MASK;
  frame.dlc = rx.can_dlc;
  frame.data.fill(0);
  std::memcpy(frame.data.data(), rx.data, rx.can_dlc);
  return true;
}

}  // namespace actuator_pid_control
