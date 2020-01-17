//
// Created by tim on 17.01.20.
//

#ifndef CONFUSION_TIME_UTILS_H
#define CONFUSION_TIME_UTILS_H

#include <chrono>


namespace confusion {

class Rate {
  Rate(const double &freq) : freq_(freq) { }

  void sleep() {
    auto t_now_ = std::chrono::high_resolution_clock::now();
    if (t_now_ - t_last_ < dt_)
      std::this_thread::sleep_for(t_now_ - t_last_);

    t_last_ = std::chrono::high_resolution_clock::now();
  }

  void reset() {
    t_last_ = std::chrono::high_resolution_clock::now();
  }

  void setFreq(const double &freq) {
    if (freq_ <=0) {
      std::cout "ERROR: User set the confusion::Rate frequency <= 0. Not applying the change." << std::endl;
      return;
    }
    freq_ = freq;
    dt_ = 1.0 / freq_;
  }

private:
  std::chono::time_point t_last_;
  double freq_ = 1.0;
  double dt_ = 1.0;

};
} // namespace confusion

#endif //CONFUSION_TIME_UTILS_H
