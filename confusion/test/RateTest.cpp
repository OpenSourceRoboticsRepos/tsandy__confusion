//
// Created by tim on 17.01.20.
//

#include <gtest/gtest.h>
#include "confusion/utilities/time_utils.h"

const double rate = 20.0; //[Hz]
const int numLoopsForTest = 20;

TEST(slow_down_test, ShouldPass) {
  confusion::Rate rate(20);

  int count = 0;
  std::vector<std::chrono::duration<double>> times(numLoopsForTest);
  rate.sleep();
  while (count < numLoopsForTest) {
    auto t_start = std::chrono::high_resolution_clock::now();

    auto t_stop = std::chrono::high_resolution_clock::now();
    times.push_back(t_stop-t_start);
    ++count;
  }
}

TEST(dont_slow_down_test, ShouldPass) {

}

int main(int argc, char **argv) {
  srand(time(NULL));
  std::cout.precision(8);

  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}