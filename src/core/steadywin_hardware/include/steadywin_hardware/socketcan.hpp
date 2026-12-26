// Minimal SocketCAN transport. Blocking read on a dedicated thread, non-blocking
// write from the control loop.
//
// SocketCAN only -- for a UART/serial adapter, bring it up as a kernel device
// with slcand first (slcand -o -s8 /dev/ttyTHS0 can0 && ip link set can0 up) so
// the same code path serves both. That keeps the bitrate and error handling in
// the kernel where they belong, instead of reimplementing the Lawicel ASCII
// protocol in the control loop.
#ifndef STEADYWIN_HARDWARE__SOCKETCAN_HPP_
#define STEADYWIN_HARDWARE__SOCKETCAN_HPP_

#include <fcntl.h>
#include <poll.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <string>

#include "steadywin_hardware/steadywin_protocol.hpp"

namespace steadywin_hardware
{

class SocketCan
{
public:
  SocketCan() = default;
  ~SocketCan() {close_();}

  bool open(const std::string & ifname, std::string & error)
  {
    close_();
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) {error = std::string("socket(): ") + std::strerror(errno); return false;}

    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
      error = ifname + ": " + std::strerror(errno) + " (is the interface up?)";
      close_();
      return false;
    }
    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
      error = std::string("bind(): ") + std::strerror(errno);
      close_();
      return false;
    }
    // A 100 ms read timeout, so the rx thread can notice a shutdown request
    // instead of blocking forever on a silent bus.
    struct timeval tv {};
    tv.tv_usec = 100000;
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    // Enlarge the tx queue and refuse to block on it. write() is called from
    // the ros2_control update loop: if the queue fills - a wedged transceiver,
    // a bus with no other node to ACK - a blocking write would stall the
    // whole control loop, taking the robot down rather than just the CAN link.
    // Dropping a frame and counting it is the right failure here, because the
    // next cycle sends a fresh command 10 ms later anyway.
    const int flags = ::fcntl(fd_, F_GETFL, 0);
    if (flags >= 0) {::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);}
    int sndbuf = 64 * 1024;
    ::setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    name_ = ifname;
    return true;
  }

  bool isOpen() const {return fd_ >= 0;}
  const std::string & name() const {return name_;}

  /// Non-blocking. Returns false if the frame could not be queued, which the
  /// caller counts rather than retries: a stale command is worth less than a
  /// stalled control loop.
  bool send(const Frame & f)
  {
    if (fd_ < 0) {return false;}
    struct can_frame cf {};
    cf.can_id = f.id;                       // standard 11-bit, no flags
    cf.can_dlc = f.dlc;
    std::memcpy(cf.data, f.data.data(), f.dlc);
    return ::write(fd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf));
  }

  /// Waits up to 100 ms for a frame. Returns false on timeout or error; true
  /// with `out` filled on success. The socket is O_NONBLOCK (for send()), so
  /// the wait must be a poll(): a bare read() would return EAGAIN at once and
  /// the rx thread would busy-spin a whole CPU core (SO_RCVTIMEO is ignored on
  /// non-blocking sockets).
  bool recv(Frame & out)
  {
    if (fd_ < 0) {return false;}
    struct pollfd pfd {fd_, POLLIN, 0};
    if (::poll(&pfd, 1, 100) <= 0) {return false;}
    struct can_frame cf {};
    const ssize_t n = ::read(fd_, &cf, sizeof(cf));
    if (n != static_cast<ssize_t>(sizeof(cf))) {return false;}
    if (cf.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) {return false;}
    out.id = cf.can_id & CAN_SFF_MASK;
    out.dlc = cf.can_dlc;
    std::memcpy(out.data.data(), cf.data, cf.can_dlc);
    return true;
  }

private:
  void close_()
  {
    if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  }
  int fd_{-1};
  std::string name_;
};

}  // namespace steadywin_hardware
#endif  // STEADYWIN_HARDWARE__SOCKETCAN_HPP_
