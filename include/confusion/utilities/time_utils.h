//
// Created by tim on 17.01.20.
//

#ifndef CONFUSION_TIME_UTILS_H
#define CONFUSION_TIME_UTILS_H

#include <chrono>
#include <thread>

namespace confusion {

class Rate {
public:
  Rate(const double &freq) {
    setFreq(freq);
  }

  void sleep() {
    std::this_thread::sleep_until(t_last_ + dt_);

    t_last_ = std::chrono::high_resolution_clock::now();
  }

  void reset() {
    t_last_ = std::chrono::high_resolution_clock::now();
  }

  void setFreq(const double &freq) {
    if (freq <= 0) {
      std::cout << "ERROR: User set the confusion::Rate frequency <= 0. Not applying the change." << std::endl;
      return;
    }
    if (freq > 1000) {
      std::cout << "WARNING: confusion::Rate will overrun considerably for rates higher than 1 kHz." << std::endl;
    }
    freq_ = freq;
    double dt_double = 1.0 / freq_ * 1.0e9;
    dt_ = std::chrono::nanoseconds((long int)dt_double);
//    std::cout << "Rate freq set to " << freq_ << "; dt_double=" << dt_double << "; dt nsecs=" << dt_.count() << std::endl;
    reset();
  }

  const std::chrono::nanoseconds &dt() const { return dt_; }

private:
  std::chrono::high_resolution_clock::time_point t_last_;
  double freq_ = 1.0;
  std::chrono::nanoseconds dt_ = std::chrono::nanoseconds((long int)1e9);

};

class Timer {
public:
  Timer() {
    t_start_ = std::chrono::high_resolution_clock::now();
  }

  double getDuration() {
    return std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t_start_).count();
  }

  void reset() {
    t_start_ = std::chrono::high_resolution_clock::now();
  }

private:
  std::chrono::high_resolution_clock::time_point t_start_;
};

class RateLimiter {
public:
  RateLimiter(const double &freq) {
    setFrequency(freq);
  }

  void setFrequency(const double &freq) {
    if (freq <=0) {
      std::cout << "ERROR: User set the confusion::RateLimiter frequency <= 0. Not applying the change." << std::endl;
      return;
    }
    if (freq > 1000) {
      std::cout << "WARNING: confusion::RateLimiter will overrun considerably for rates higher than 1 kHz." << std::endl;
    }
    dt_ = 1.0 / freq;
//    std::cout << "Rate freq set to " << freq_ << "; dt_double=" << dt_double << "; dt nsecs=" << dt_.count() << std::endl;
    timer_.reset();
  }

  // Return true if there has been enough time since the last accepted cycle
  bool check() {
    if (timer_.getDuration() >= dt_) {
      timer_.reset();
      return true;
    }
    return false;
  }

  void reset() {
    timer_.reset();
  }

private:
  Timer timer_;
  double dt_; // [sec]
};

inline double cpuTimeNow() {
  auto current_time = std::chrono::system_clock::now();
  auto duration_in_seconds = std::chrono::duration<double>(current_time.time_since_epoch());
  return duration_in_seconds.count();
}

} // namespace confusion

#endif //CONFUSION_TIME_UTILS_H
