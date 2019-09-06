/*
 * Copyright 2018 ETH Zurich, Timothy Sandy
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef CONFUSION_INCLUDE_JOINTANGLEBUFFER_H_
#define CONFUSION_INCLUDE_JOINTANGLEBUFFER_H_

#include <boost/circular_buffer.hpp>
#include <Eigen/Core>

namespace confusion {

template<size_t N>
class MeasurementBuffer {
 public:
  MeasurementBuffer(size_t queueSize) : buffer(queueSize) {}

  void addMeasurement(double t, Eigen::Matrix<double, N, 1> &meas) {
    buffer.push_back(std::pair<double, Eigen::Matrix < double, N, 1>>
    (t, meas));
  }

  //todo Allow the user to send a guess of where the measurement is in the buffer to speed up repeated queries from the same time
  bool get(const double &t, Eigen::Matrix<double, N, 1> &meas_out) {
    if (buffer.empty()) {
      printf("MeasurementBuffer is empty!\n");
      return false;
    }
    if (t < buffer.front().first) {
      printf("Requested the joint angles at a time earlier than those stored"
             " in the buffer. t_query=%15.4f, t_front=%15.4f\n", t, buffer.front().first);
      return false;
    }

    std::pair<double, Eigen::Matrix < double, N, 1>> previous;
    do {
      previous = buffer.front();
      buffer.pop_front();

      if (buffer.empty()) {
        meas_out = previous.second;
        if (t - previous.first > 0.002) { //Allow queries to come a little bit later than the measurements since we are reading the Kinova measurements slower than the controller is running
          printf("Requested the joint angles at a time later than those stored"
                 " in the buffer. t_query=%15.4f, t_back=%15.4f\n", t, previous.first);
          return false;
        } else
          return true;
      }
    } while (t > buffer.front().first);

    meas_out = interpolate(t, previous, buffer.front());

    return true;
  }

 private:
  boost::circular_buffer<std::pair<double, Eigen::Matrix < double, N, 1>>> buffer;

  Eigen::Matrix<double, N, 1> interpolate(const double &t,
                                          const std::pair<double, Eigen::Matrix < double, N, 1>> & meas0,
                                          const std::pair<double, Eigen::Matrix < double, N, 1>>& meas1) {
//		printf("t=%f, t0=%f, t1=%f",t,meas0.first,meas1.first);
    return meas0.second + (meas1.second - meas0.second) * (t - meas0.first) / (meas1.first - meas0.first);
  }
};

} // namespace confusion

#endif /* CONFUSION_INCLUDE_JOINTANGLEBUFFER_H_ */
