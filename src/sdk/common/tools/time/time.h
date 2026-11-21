#pragma once

#include <climits> // LONG_MAX
#include <cmath>   // std::floor/std::round
#include <cstdio>
#include <iomanip> // for std::setw, std::setfill
#include <sstream> // for std::stringstream
#include <string>

#include <glog/logging.h>

#ifndef NDEBUG
#define TASSERT(condition, message)                                            \
  do {                                                                         \
    if (!(condition)) {                                                        \
      LOG(ERROR) << "[TIME] " << "Assertion `" #condition "` failed: " << message;      \
    }                                                                          \
  } while (false)
#else
#include <cassert> // assert
#define TASSERT(condition, message)                                            \
  do {                                                                         \
    assert((condition));                                                       \
  } while (false)
#endif

namespace SLAM {
namespace Common {

inline void NormalizeTime(uint32_t &sec32, uint32_t &nsec32) { // NOLINT
  uint64_t nsec64 = nsec32;
  sec32 += (nsec64 / 1000000000L);
  nsec32 = (nsec64 % 1000000000L);
}

struct Time {
  Time() : sec(0), nsec(0) {}

  /*
   * @brief Construction from nanoseconds
   */
  explicit Time(const uint64_t &nanosec) { FromNSec(nanosec); }

  /*
   * @brief Construction from sec and nanoseconds
   */
  Time(const uint32_t &_sec, const uint32_t &_nsec) : sec(_sec), nsec(_nsec) {
    NormalizeTime(sec, nsec);
  }

  /*
   * @brief from nanoseconds
   */
  void FromNSec(const uint64_t &nanosec) {
    sec = static_cast<uint32_t>(nanosec / 1000000000L);
    nsec = static_cast<uint32_t>(nanosec % 1000000000L);
    NormalizeTime(sec, nsec);
  }

  /*
   * @brief from seconds
   */
  void FromSec(const double &time) {
    sec = static_cast<uint32_t>(std::floor(time));
    nsec = static_cast<uint32_t>(std::round((time - sec) * 1e9));
  }

  /*
   * @brief Convert to nanoseconds
   */
  uint64_t ToNSec() const {
    return static_cast<uint64_t>(sec) * 1000000000L +
           static_cast<uint64_t>(nsec);
  }

  /*
   * @brief Convert to seconds
   */
  double ToSec() const {
    return static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  }

  /*
   * @brief Convert to string "%Y-%m-%d-%H-%M-%S"
   */
  std::string ToString() const { return ToString(ToNSec()); }
  /*
   * @brief Convert to string "%Y-%m-%d-%H-%M-%S"
   */
  static std::string ToString(const uint64_t &ns) {
    timeval tv;
    tv.tv_sec = static_cast<__time_t>(ns / 1e9);
    tv.tv_usec = static_cast<__suseconds_t>(ns / 1e3 - tv.tv_sec * 1e6);
    unsigned int ms = tv.tv_usec / 1000;

    // Ensure ms is within 0-999 range
    ms = std::min(ms, 999u);

    time_t time_val(tv.tv_sec);
    struct tm stm;
    localtime_r(&time_val, &stm);

    char buffer[64];
    strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &stm);

    // Use stringstream for safer formatting
    std::stringstream ss;
    ss << buffer << '.' << std::setfill('0') << std::setw(3) << ms;

    return ss.str();
  }

  Time operator+(const Time &rhs) const {
    uint64_t sec64 =
        static_cast<uint64_t>(this->sec) + static_cast<uint64_t>(rhs.sec);
    uint64_t nsec64 =
        static_cast<uint64_t>(this->nsec) + static_cast<uint64_t>(rhs.nsec);
    sec64 += (nsec64 / 1000000000L);
    nsec64 = (nsec64 % 1000000000L);
    TASSERT(sec64 < LONG_MAX, "Time out of range int32_t");
    TASSERT(nsec64 < LONG_MAX, "Time out of range int32_t");
    return Time(static_cast<uint32_t>(sec64), static_cast<uint32_t>(nsec64));
  }

  Time &operator+=(const Time &rhs) {
    *this = *this + rhs;
    return *this;
  }

  Time operator-(const Time &rhs) const {
    TASSERT(this->sec >= rhs.sec, "Time subtraction require t0.sec >= t1.sec.");
    int64_t sec64 =
        static_cast<int64_t>(this->sec) - static_cast<int64_t>(rhs.sec);
    int64_t nsec64 =
        static_cast<int64_t>(this->nsec) - static_cast<int64_t>(rhs.nsec);
    if (sec64 <= 0) {
      TASSERT(nsec64 >= 0, "Time subtraction requires t0.nsec >= t1.nsec "
                           " while t0.sec <= t1.sec");
    }
    if (nsec64 < 0) {
      TASSERT(sec64 > 0, "Time subtraction requires t0.sec - t1.sec > 0"
                         " while t0.nsec < t1.nsec");
      sec64 -= 1;
      nsec64 += 1000000000L;
    }
    return Time(static_cast<uint32_t>(sec64), static_cast<uint32_t>(nsec64));
  }

  Time &operator-=(const Time &rhs) {
    *this = *this - rhs;
    return *this;
  }

  bool operator>(const Time &rhs) const {
    if (this->sec > rhs.sec) {
      return true;
    } else if (this->sec < rhs.sec) {
      return false;
    } else {
      return this->nsec > rhs.nsec;
    }
  }

  bool operator>=(const Time &rhs) {
    if (this->sec > rhs.sec) {
      return true;
    } else if (this->sec < rhs.sec) {
      return false;
    } else {
      return this->nsec >= rhs.nsec;
    }
  }

  bool operator<(const Time &rhs) const {
    if (this->sec < rhs.sec) {
      return true;
    } else if (this->sec > rhs.sec) {
      return false;
    } else {
      return this->nsec < rhs.nsec;
    }
  }
  bool operator<=(const Time &rhs) const {
    if (this->sec < rhs.sec) {
      return true;
    } else if (this->sec > rhs.sec) {
      return false;
    } else {
      return this->nsec <= rhs.nsec;
    }
  }

  bool operator==(const Time &rhs) const {
    return ((this->sec == rhs.sec) && (this->nsec == rhs.nsec));
  }

  bool operator!=(const Time &rhs) const { return !((*this) == rhs); }

  uint32_t sec;
  uint32_t nsec;
};

inline std::ostream &operator<<(std::ostream &os, const Time &rhs) {
  os << rhs.sec << "." << rhs.nsec;
  return os;
}

template <class T> using duration = std::chrono::duration<T>;
using nanoseconds = std::chrono::nanoseconds;
using microseconds = std::chrono::microseconds;
using milliseconds = std::chrono::milliseconds;
using seconds = std::chrono::seconds;
using minutes = std::chrono::minutes;
using hours = std::chrono::hours;
using timepoint = std::chrono::time_point<std::chrono::high_resolution_clock>;

/*
 * @brief Clock interface class
 */
class ClockInterface {
public:
  virtual ~ClockInterface() {}

  virtual Time Now() = 0;
};

/*
 * @brief Native clock using std::chrono
 */
class NativeClock : public ClockInterface {
public:
  virtual ~NativeClock() = default;

  Time Now() override;

private:
};

/*
 * @brief Return current time, maybe a virtual clock when in double speed
 * running
 */
Time Now();

/*
 * @brief Return native current time
 */
Time NativeNow();

/*
 * @brief Set clock
 */
void SetGlobalClock(ClockInterface *); // NOLINT

} // namespace Common

} // namespace SLAM
