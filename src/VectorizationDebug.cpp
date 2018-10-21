/*
 * Copyright 2018 Timothy Sandy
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

#include <iostream>

#include <gtest/gtest.h>

#include "confusion/ConFusor.h"
#include "confusion/ProcessChain.h"
#include "confusion/UpdateMeasurement.h"
#include "confusion/MeasurementManager.h"
#include "confusion/State.h"
#include "confusion/StateVector.h"
#include "confusion/StaticParameterVector.h"

using namespace confusion;

class TestUpdateMeas : public UpdateMeasurement {
 public:
  TestUpdateMeas(int measType, double t) : UpdateMeasurement(measType, t, "test", false) {}

  ~TestUpdateMeas() {}

  bool createCostFunction(std::vector<Parameter> &stateParameters,
                          StaticParameterVector &staticParameterVector,
                          std::unique_ptr<ceres::CostFunction> &costFunctionPtr,
                          std::unique_ptr<ceres::LossFunction> &lossFunctionPtr,
                          std::vector<double *> &parameterDataVector,
                          std::vector<Parameter *> &linkedStateParameters,
                          std::vector<Parameter *> &linkedStaticParameters) {
    return true;
  }

  int residualDimension() { return 1; }
};

class TestProcessChain : public ProcessChain {
 public:
  TestProcessChain() : ProcessChain("test", false) {}

  bool createCostFunction(std::vector<Parameter> &startStateParameters,
                          std::vector<Parameter> &endStateParameters,
                          StaticParameterVector &staticParameterVector,
                          std::unique_ptr<ceres::CostFunction> &costFunctionPtr,
                          std::unique_ptr<ceres::LossFunction> &lossFunctionPtr,
                          std::vector<double *> &parameterDataVector,
                          std::vector<Parameter *> &linkedStartStateParameters,
                          std::vector<Parameter *> &linkedEndStateParameters,
                          std::vector<Parameter *> &linkedStaticParameters) {
    return true;
  }

  int residualDimension() { return 1; }
};

class TestState : public State {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  TestState(double t, int numProcessSensors, int numUpdateSensors) : State(t, numProcessSensors, numUpdateSensors),
                                                                     state1(Eigen::Vector4d::Zero()){

    for (int i = 0; i < numProcessSensors; ++i) {
      processChains_[i] = std::make_shared<TestProcessChain>();
    }
    parameters_.push_back(Parameter(state1.data(), 3, "test"));
  }

  TestState(const TestState *in) : State(in->t_, in->numProcessSensors_, in->numUpdateSensors_) {
    for (int i = 0; i < in->numProcessSensors_; ++i) {
      processChains_[i] = std::make_shared<TestProcessChain>();
    }
    parameters_.push_back(in->parameters_[0].clone(state1.data()));
  }

  bool initFirstState(const std::vector<std::deque<std::shared_ptr<ProcessMeasurement>>> &processMeasBuffer,
                      const std::vector<std::deque<std::shared_ptr<UpdateMeasurement>>> &updateMeasBuffer,
                      StaticParameterVector &staticParameters) {
    return true;
  }

  std::shared_ptr<State> createNextState(
      const std::vector<std::deque<std::shared_ptr<ProcessMeasurement>>> &processMeasBuffer,
      const std::vector<std::deque<std::shared_ptr<UpdateMeasurement>>> &updateMeasBuffer,
      StaticParameterVector &staticParameters) {
    std::shared_ptr<TestState> out(new TestState(this));

    if (updateMeasBuffer[0].empty()) {
      std::cout << "Next state not created\n";
      return nullptr;
    }

    double tMin = out->t_ + 1;
    for (auto &&updateMeas : updateMeasBuffer) {
      if (!updateMeas.empty()) {
        tMin = std::min(updateMeas.front()->t(), tMin);
      }
    }
    out->t_ = tMin;
    return std::dynamic_pointer_cast<State>(out);
  }

 private:
  Eigen::Vector4d state1;
  Eigen::Quaterniond quat;
  Pose<double> T_w_i;
};

class TestClass {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  TestClass() { }

  TestClass(const TestClass *in) { }

  Eigen::Vector4d state1;
};

// Creates clean setup of Confusor, with one update measurement at t=1, and at t=2, and process measurements from 0:0.25:2.75
void setupConfusor(ConFusor &confusor, const int numProcessSensors, const int numUpdateSensors) {
  int freq = 4;
  for (int i = 0; i <= 2 * freq; i += 1) {
    double t = i / static_cast<double>(freq);
    for (int sensor = 0; sensor < numProcessSensors; ++sensor) {
      confusor.addProcessMeasurement(std::make_shared<ProcessMeasurement>(sensor, t));
    }
    if (i > 0 && i % freq == 0) {
      for (int sensor = 0; sensor < numUpdateSensors; ++sensor) {
        confusor.addUpdateMeasurement(std::make_shared<TestUpdateMeas>(sensor, t));
      }
      confusor.assignMeasurements();
    }
  }
}

// Last process measurement -> don't add
void runTest() {
  const int numProcessSensors = 1;
  const int numUpdateSensors = 1;
  double tState = 0;
  std::cout << "here1" << std::endl;
  TestClass tastClass;
  std::cout << "here2" << std::endl;
//    TestState firstState(tState, numProcessSensors,  numUpdateSensors);
//  State firstBaseState(tState, numProcessSensors, numUpdateSensors);
  std::cout << "here2.1" << std::endl;
  TestState firstState(tState, numProcessSensors, numUpdateSensors);
//  auto firstStatePtr = std::make_shared<TestState>(tState, numProcessSensors, numUpdateSensors);
  std::shared_ptr<TestState> firstStatePtr(new TestState(tState, numProcessSensors, numUpdateSensors));
  std::cout << "here2.2" << std::endl;

  std::deque<TestState> states;
  states.push_back(firstState);
  for (int i=0; i<100; ++i) {
    TestState newState(&states.back());
    newState.t_ = states.back().t()+1.0;
    states.push_back(newState);
  }
  std::cout << "not deque of derived type" << std::endl;

  {
    std::deque<std::shared_ptr<TestClass>> statePtrs;
    std::shared_ptr<TestClass> firstClassPtr(new TestClass());
    statePtrs.push_back(firstClassPtr);
    for (int i = 0; i < 100; ++i) {
      std::shared_ptr<TestClass> newState(new TestClass(statePtrs.back().get()));
      statePtrs.push_back(newState);
    }
    std::cout << "not deque of derived class pointers" << std::endl;
  }

  std::deque<std::shared_ptr<TestState>> statePtrs;
  statePtrs.push_back(firstStatePtr);
  for (int i=0; i<100; ++i) {
//    std::cout << "i=" << i << std::endl;
    std::shared_ptr<TestState> newState(new TestState(statePtrs.back().get()));
    newState->t_ = statePtrs.back()->t()+1.0;
    statePtrs.push_back(newState);
  }
  std::cout << "not deque of derived pointers" << std::endl;

  //Is it the StateVector?
  StateVector stateVector_(firstStatePtr);
  for (int i=0; i<100; ++i) {
    stateVector_.pushState(std::shared_ptr<TestState>(new TestState(firstState)));
    firstState.t_ += 1.0;
  }
  std::cout << "not StateVector" << std::endl;

  MeasurementManager measurementManager(numProcessSensors, numUpdateSensors);
  StateVector stateVector(firstStatePtr);
  StaticParameterVector staticParameters;

  while (tState < 10.0) {
    double tProcess = tState+0.1;
    while (tProcess <= tState+1.0) {
      measurementManager.addProcessMeasurement(std::make_shared<ProcessMeasurement>(0, tProcess));
      tProcess += 0.1;
    }
    tState += 1.0;
    measurementManager.addUpdateMeasurement(std::make_shared<TestUpdateMeas>(0, tState));
    measurementManager.assignMeasurements(stateVector, staticParameters);
  }

  ConFusor confusor(firstStatePtr); //.sharedBasePointer());
  std::cout << "here4" << std::endl;
  setupConfusor(confusor, numProcessSensors, numUpdateSensors);

  double tProcess = 2.5;
  confusor.addProcessMeasurement(std::make_shared<ProcessMeasurement>(0, tProcess));
  confusor.addProcessMeasurement(std::make_shared<ProcessMeasurement>(0, tProcess + 0.25));
  confusor.assignMeasurements();

  confusor.addUpdateMeasurement(std::make_shared<TestUpdateMeas>(0, 3));
  confusor.assignMeasurements();
}

int main(int argc, char **argv) {
  srand(time(NULL));
  std::cout.precision(12);

  runTest();

  return 0;
}

