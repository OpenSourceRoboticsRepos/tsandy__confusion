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
//    auto t_now_ = std::chrono::high_resolution_clock::now();
//    if (t_now_ - t_last_ < dt_)
//      std::this_thread::sleep_for(t_now_ - t_last_);

    std::this_thread::sleep_until(t_last_ + dt_);

    t_last_ = std::chrono::high_resolution_clock::now();
  }

  void reset() {
    t_last_ = std::chrono::high_resolution_clock::now();
  }

  void setFreq(const double &freq) {
    if (freq_ <=0) {
      std::cout << "ERROR: User set the confusion::Rate frequency <= 0. Not applying the change." << std::endl;
      return;
    }
    freq_ = freq;
    double dt_double = 1.0 / freq_ * 1.0e9;
    dt_ = std::chrono::nanoseconds((long int)dt_double);
    std::cout << "Rate freq set to " << freq_ << "; dt_double=" << dt_double << "; dt nsecs=" << dt_.count() << std::endl;
    reset();
  }

private:
  std::chrono::high_resolution_clock::time_point t_last_;
  double freq_ = 1.0;
  std::chrono::nanoseconds dt_ = std::chrono::nanoseconds((long int)1e9);

};
} // namespace confusion

#endif //CONFUSION_TIME_UTILS_H
