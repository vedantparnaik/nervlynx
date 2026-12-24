// The simulated motor board, as the C++ rover sees it. See sim/bench_board.py.
#pragma once

#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

inline int64_t monotonic_ns() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

inline void send_to_board(const char* text) {
  static const int fd = [] {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, std::getenv("BENCH_BOARD"), sizeof(address.sun_path) - 1);
    const int s = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (connect(s, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) throw std::runtime_error("no motor board");
    return s;
  }();
  if (send(fd, text, std::strlen(text), 0) < 0) std::perror("motor board");
}

// Four PWM pins, two per side. The pins keep their value if this process dies.
class Motors {
 public:
  void drive(double left, double right) {
    set(0, std::fmax(left, 0.0));
    set(1, std::fmax(-left, 0.0));
    set(2, std::fmax(right, 0.0));
    set(3, std::fmax(-right, 0.0));
  }
  void stop() { drive(0.0, 0.0); }

 private:
  void set(size_t i, double value) {
    if (value == values_[i]) return;
    values_[i] = value;
    constexpr std::array<int, 4> pins = {12, 13, 18, 19};
    char text[80];
    std::snprintf(text, sizeof(text), "pin %d %.4f %lld", pins[i], value, static_cast<long long>(monotonic_ns()));
    send_to_board(text);
  }
  std::array<double, 4> values_ = {-1.0, -1.0, -1.0, -1.0};
};

// True once break_robot.py has asked for fault `name`. The first time, tell the board.
inline bool fault_now(const std::string& name) {
  static const std::string fault = std::getenv("BENCH_FAULT") ? std::getenv("BENCH_FAULT") : "";
  static bool injected = false;
  if (name != fault || !(injected || access(std::getenv("BENCH_TRIGGER"), F_OK) == 0)) return false;
  if (!injected) {
    injected = true;
    char text[64];
    std::snprintf(text, sizeof(text), "fault %lld", static_cast<long long>(monotonic_ns()));
    send_to_board(text);
  }
  return true;
}
