//
// Created by tim on 17.01.20.
//

#include <gtest/gtest.h>
#include <Eigen/Dense>
#include "confusion/utilities/time_utils.h"

const double rate_ = 1000.0; //[Hz]
const int numLoopsForTest = 20;
const long int thldNsec = 500000; // Thld set by observing typical overruns in sleep time

TEST(rate_test, ShouldPass) {
  confusion::Rate rate(rate_);

  std::vector<int> matrixSizes = {10, 100, 1000};
  for (auto dim : matrixSizes) {
    int count = 0;
    long int totalCycleTime = 0;
    long int totalCompTime = 0;
    rate.sleep();
    while (count < numLoopsForTest) {
      auto t_start = std::chrono::high_resolution_clock::now();

      Eigen::MatrixXd mat(dim, dim);
      mat.setRandom();
      mat.inverse();

      auto t_comp = std::chrono::high_resolution_clock::now();

      rate.sleep();

      auto t_stop = std::chrono::high_resolution_clock::now();

      auto compTime = std::chrono::duration_cast<std::chrono::nanoseconds>(t_comp - t_start);
      std::cout << "Computation took " << compTime.count() << " nsec" << std::endl;
      auto cycleTime = std::chrono::duration_cast<std::chrono::nanoseconds>(t_stop - t_start);
      std::cout << "With sleep took " << cycleTime.count() << " nsec" << std::endl;

      totalCompTime += compTime.count();
      totalCycleTime += cycleTime.count();
      ++count;
    }

    // Check the average computation time
    long int avgCompTime = totalCompTime / count;
    long int avgCycleTime = totalCycleTime / count;
    if (avgCompTime > rate.dt().count() + thldNsec) {
      // Cycle and comp times should be similar since computation was overrunning
      std::cout << "Computation was overrunning. avgCompTime = " << avgCompTime << "; avgCycleTime = " << avgCycleTime << std::endl;
      ASSERT_LT(abs(avgCycleTime - avgCompTime), thldNsec);
    }
    else {
      // Cycle time should match rate dt
      std::cout << "Computation was not overrunning. avgCompTime = " << avgCompTime << "; avgCycleTime = " << avgCycleTime << std::endl;
      ASSERT_LT(abs(avgCycleTime - rate.dt().count()), thldNsec);
    }
  }
}

TEST(sleep_timer, ShouldPass) {
  confusion::Rate rate(rate_);

  long int totalCycleTime = 0;
  int count = 0;
  while (count < rate_*4) {
    rate.sleep();
    auto t_start = std::chrono::high_resolution_clock::now();
    rate.sleep();
    auto t_stop = std::chrono::high_resolution_clock::now();
    auto cycleTime = std::chrono::duration_cast<std::chrono::nanoseconds>(t_stop - t_start);
    totalCycleTime += cycleTime.count();
    ++count;
  }

  ASSERT_LT(abs(totalCycleTime / (rate_*4) - rate.dt().count()), thldNsec);
  std::cout << "Avg cycle time = " << totalCycleTime / (rate_*4) << "; dt expected = " << rate.dt().count() << std::endl;
}

int main(int argc, char **argv) {
  srand(time(NULL));
  std::cout.precision(8);

  testing::InitGoogleTest(&argc, argv);

//  if (argc != 2) {
//    std::cout << "ERROR: User should pass the matrix size at runtime" << std::endl;
//    return 0;
//  }
//
//  matrixDim_ = std::stoi(argv[1]);
//  std::cout << "Running test for matrices size " << matrixDim_ << std::endl;

  return RUN_ALL_TESTS();
}