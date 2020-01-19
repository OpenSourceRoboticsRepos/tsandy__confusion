//
// Created by tim on 17.01.20.
//

#include <gtest/gtest.h>
#include <Eigen/Dense>
#include "confusion/utilities/time_utils.h"

int matrixDim_;
const double rate = 20.0; //[Hz]
const int numLoopsForTest = 20;

TEST(slow_down_test, ShouldPass) {
  confusion::Rate rate(20);

  int count = 0;
  std::vector<std::chrono::nanoseconds> times(numLoopsForTest);
  rate.sleep();
  while (count < numLoopsForTest) {
    auto t_start = std::chrono::high_resolution_clock::now();

    Eigen::MatrixXd mat(matrixDim_, matrixDim_);
    mat.setRandom();
    mat.inverse();

    std::cout << "Computation took " << std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::high_resolution_clock::now() - t_start).count() << " nsec" << std::endl;

    rate.sleep();

    auto t_stop = std::chrono::high_resolution_clock::now();

    std::cout << "With sleep took " << std::chrono::duration_cast<std::chrono::nanoseconds>(t_stop - t_start).count() << " nsec" << std::endl;

    times.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(t_stop - t_start));
    ++count;
  }
}

//TEST(dont_slow_down_test, ShouldPass) {
//
//}

int main(int argc, char **argv) {
  srand(time(NULL));
  std::cout.precision(8);

  testing::InitGoogleTest(&argc, argv);

  if (argc != 2) {
    std::cout << "ERROR: User should pass the matrix size at runtime" << std::endl;
    return 0;
  }

  matrixDim_ = std::stoi(argv[1]);
  std::cout << "Running test for matrices size " << matrixDim_ << std::endl;

  return RUN_ALL_TESTS();
}