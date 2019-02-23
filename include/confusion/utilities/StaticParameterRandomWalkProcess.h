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

#ifndef INCLUDE_CONFUSION_MODELS_STATICPARAMETERRANDOMWALKPROCESS_H_
#define INCLUDE_CONFUSION_MODELS_STATICPARAMETERRANDOMWALKPROCESS_H_

#include <Eigen/Core>
#include <ceres/ceres.h>
#include "confusion/Parameter.h"

namespace confusion {

class StaticParameterRandomWalkProcess;

class StaticParameterRandomWalkProcessCost : public ceres::CostFunction {
 public:
  StaticParameterRandomWalkProcessCost(StaticParameterRandomWalkProcess *randomWalkProcess) :
      randomWalkProcess_(randomWalkProcess) {
    mutable_parameter_block_sizes()->push_back(randomWalkProcess_->parameterPtr_->globalSize());
    set_num_residuals(randomWalkProcess_->parameterPtr_->localSize());
  }

  bool Evaluate(double const* const* x, double* residuals, double** jacobians) const;

 private:
  StaticParameterRandomWalkProcess *randomWalkProcess_;
};

//todo Should make another version for N many state/static parameters with dynamic cost function size and inheriting from ProcessChain for general usage

/**
 * Random walk process chain, to apply to a single static parameter
 */
class StaticParameterRandomWalkProcess {
  friend StaticParameterRandomWalkProcessCost;
 public:
  StaticParameterRandomWalkProcess(confusion::Parameter *parameterPtr,const FixedParameter &fixedParameter,
        const double &processNoise, const double& dt) :
      parameterPtr_(parameterPtr),
      fixedParameter_(fixedParameter),
      processNoise_(processNoise) { }

  ~StaticParameterRandomWalkProcess() {}

  void addCostFunctionToProblem(ceres::Problem* problem) {
    if (!costFunction_) {
      costFunction_ = std::unique_ptr<ceres::CostFunction>(new StaticParameterRandomWalkProcessCost(this));
      parameterBlocks_.push_back(parameterPtr_->data_);
    }

    residualBlockId_ = problem->AddResidualBlock(costFunction_.get(), NULL, parameterBlocks_);
  }

  void updateDt(const double &dt) {
    w_ = 1.0 / processNoise_ / sqrt(dt);
  }

  int residualDimension() { return (int)parameterPtr_->localSize(); }
  size_t parameterLocalSize() const { return parameterPtr_->localSize(); }
  size_t parameterGlobalSize() const { return parameterPtr_->size(); }

 protected:
  confusion::Parameter *parameterPtr_;
  const FixedParameter &fixedParameter_;
  const double processNoise_;
  double w_; ///< Process noise variance inverse-square-root w=1/sigma_x/sqrt(dt). Units [1 / unit of parameter/ sqrt(sec)].

  std::unique_ptr<ceres::CostFunction> costFunction_ = nullptr;
  std::vector<double*> parameterBlocks_;

  ceres::ResidualBlockId residualBlockId_; ///< The address of the residual block tied to this measurement. This is used to marginalize states without rebuilding the problem.
};

bool StaticParameterRandomWalkProcessCost::Evaluate(double const* const* x, double* residuals, double** jacobians) const {
#ifdef COST_DEBUG
  std::cout << "Starting StaticParameterRandomWalkProcessCost" << std::endl;
#endif
  randomWalkProcess_->parameterPtr_->parameterization_->boxMinus(
      randomWalkProcess_->fixedParameter_.data().data(), x[0], residuals);
  for (int i=0; i<randomWalkProcess_->parameterLocalSize(); ++i)
    residuals[i] *= randomWalkProcess_->w_;

  if (jacobians[0]) {
    Eigen::MatrixXd dd_dx =
        randomWalkProcess_->parameterPtr_->parameterization_->boxMinusJacobian(
            randomWalkProcess_->fixedParameter_.data().data(), x[0]);
//std::cout << "dd_dxi: " << dd_dxi << std::endl;

    Eigen::Map<Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> > de_dxi(
        jacobians[0], randomWalkProcess_->parameterLocalSize(), randomWalkProcess_->parameterGlobalSize());

//std::cout << "W portion: " << W.block(0, residualIndex, errorSize, marginalizedParams_[i].localSize()) << std::endl;
    de_dxi = randomWalkProcess_->w_ * dd_dx;
  }

#ifdef COST_DEBUG
  std::cout << "StaticParameterRandomWalkProcessCost done" << std::endl;
#endif

  return true;
}

} //namespace confusion



#endif /* INCLUDE_CONFUSION_MODELS_STATICPARAMETERRANDOMWALKPROCESS_H_ */
