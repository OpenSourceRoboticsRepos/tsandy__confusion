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

#ifndef INCLUDE_CONFUSION_MODELS_RANDOMWALKPROCESS_H_
#define INCLUDE_CONFUSION_MODELS_RANDOMWALKPROCESS_H_

#include <Eigen/Core>
#include <ceres/ceres.h>
#include "confusion/ProcessChain.h"

namespace confusion {

template<size_t GLOBAL_SIZE=0, size_t LOCAL_SIZE=0>
class RandomWalkProcess;

template<size_t GLOBAL_SIZE, size_t LOCAL_SIZE>
class RandomWalkProcessCost : public ceres::CostFunction {
 public:
  RandomWalkProcessCost(RandomWalkProcess<GLOBAL_SIZE, LOCAL_SIZE> *randomWalkProcess) :
      randomWalkProcess_(randomWalkProcess) {
    mutable_parameter_block_sizes()->push_back(GLOBAL_SIZE);
    set_num_residuals(LOCAL_SIZE);
  }

  bool Evaluate(double const* const* x, double* residuals, double** jacobians) const {
#ifdef COST_DEBUG
    std::cout << "Starting RandomWalkProcessCost" << std::endl;
#endif
    randomWalkProcess_->parameterPtr_->parameterization_->boxMinus(
        randomWalkProcess_->fixedParameter_.data().data(), x[0], residuals[0]);
    for (int i=0; i<LOCAL_SIZE; ++i)
      residuals[i] *= randomWalkProcess_->w_;

    if (jacobians[0]) {
      Eigen::MatrixXd dd_dx =
          randomWalkProcess_->parameterPtr_->parameterization_->boxMinusJacobian(
              randomWalkProcess_->fixedParameter_.data().data(), x[0]);
//std::cout << "dd_dxi: " << dd_dxi << std::endl;
      Eigen::Map<Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> > de_dxi(
          jacobians[0], LOCAL_SIZE, GLOBAL_SIZE);

//std::cout << "W portion: " << W.block(0, residualIndex, errorSize, marginalizedParams_[i].localSize()) << std::endl;
      de_dxi = randomWalkProcess_->w_ * dd_dx;
    }

#ifdef COST_DEBUG
    std::cout << "RandomWalkProcessCost done" << std::endl;
#endif

    return true;
  }

 private:
  RandomWalkProcess<GLOBAL_SIZE, LOCAL_SIZE> *randomWalkProcess_;
};

//todo Could make another version for N many state/static parameters with dynamic cost function size

/**
 * Random walk process chain, to apply to a single static parameter
 * @tparam GLOBAL_SIZE Global size of the parameter
 * @tparam LOCAL_SIZE Local size of the parameter
 */
template<size_t GLOBAL_SIZE, size_t LOCAL_SIZE>
class RandomWalkProcess : public confusion::ProcessChain {
 public:
  RandomWalkProcess(confusion::Parameter *parameterPtr,const FixedParameter &fixedParameter,
        const double &processNoise, const double& dt) :
      confusion::ProcessChain("RWP", false),
      parameterPtr_(parameterPtr),
      fixedParameter_(fixedParameter) {
    w_ = 1.0 / processNoise / sqrt(dt);
  }

  ~RandomWalkProcess() {}

  bool createCostFunction(std::vector<confusion::Parameter> &stateParameters,
                          confusion::StaticParameterVector &staticParameterVector,
                          std::unique_ptr<ceres::CostFunction> &costFunctionPtr,
                          std::unique_ptr<ceres::LossFunction> &lossFunctionPtr,
                          std::vector<double *> &parameterDataVector,
                          std::vector<confusion::Parameter *> &linkedStateParameters,
                          std::vector<confusion::Parameter *> &linkedStaticParameters) {
    parameterDataVector.push_back(parameterPtr_->data_);
    linkedStaticParameters.push_back(parameterPtr_);

    std::unique_ptr<ceres::CostFunction> costFunctionPtr_(
        new ceres::AutoDiffCostFunction<RandomWalkProcessCost, GLOBAL_SIZE, LOCAL_SIZE>(
            new RandomWalkProcessCost<GLOBAL_SIZE, LOCAL_SIZE>(this)));
    costFunctionPtr = std::move(costFunctionPtr_);

    lossFunctionPtr.reset();

    return true;
  }

  int residualDimension() { return (int)LOCAL_SIZE; }

 protected:
  confusion::Parameter *parameterPtr_;
  const FixedParameter &fixedParameter_;
  const double &w_; ///< Process noise variance inverse-square-root w=1/sigma_x/sqrt(dt). Units [1 / unit of parameter/ sqrt(sec)].
};

//template<size_t GLOBAL_SIZE, size_t LOCAL_SIZE>
//bool RandomWalkProcessCost<GLOBAL_SIZE, LOCAL_SIZE>::Evaluate(double const* const* x, double* residuals, double** jacobians) const {
//#ifdef COST_DEBUG
//  std::cout << "Starting RandomWalkProcessCost" << std::endl;
//#endif
//  randomWalkProcess_->parameterPtr_->parameterization_->boxMinus(
//      randomWalkProcess_->fixedParameter_.data().data(), x[0], residuals[0]);
//  for (int i=0; i<LOCAL_SIZE; ++i)
//    residuals[i] *= randomWalkProcess_->w_;
//
//  if (jacobians[0]) {
//    Eigen::MatrixXd dd_dx =
//        randomWalkProcess_->parameterPtr_->parameterization_->boxMinusJacobian(
//            randomWalkProcess_->fixedParameter_.data().data(), x[0]);
//    for (int i=0; i<LOCAL_SIZE * GLOBAL_SIZE; ++i)
//      residuals[i] *= w_;
////std::cout << "dd_dxi: " << dd_dxi << std::endl;
//    Eigen::Map<Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> > de_dxi(
//        jacobians[i], LOCAL_SIZE, GLOBAL_SIZE);
//
////std::cout << "W portion: " << W.block(0, residualIndex, errorSize, marginalizedParams_[i].localSize()) << std::endl;
//    de_dxi = randomWalkProcess_->w_ * dd_dxi;
//  }
//
//#ifdef COST_DEBUG
//  std::cout << "RandomWalkProcessCost done" << std::endl;
//#endif
//
//  return true;
//}

} //namespace confusion



#endif /* INCLUDE_CONFUSION_MODELS_RANDOMWALKPROCESS_H_ */
