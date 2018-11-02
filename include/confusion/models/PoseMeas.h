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

#ifndef INCLUDE_CONFUSION_POSEMEAS_H
#define INCLUDE_CONFUSION_POSEMEAS_H


#include "confusion/UpdateMeasurement.h"
#incldue "confusion/utilities/Pose.h"

namespace confusion {

struct PoseMeasConfig
{
  double w_trans; //[m] Translational inverse standard deviation
  double w_rot; //[rad] Rotational inverse standard deviation
};

class PoseMeas;

/**
 * Computes an error between the estimated target pose (extracted from the state) and the measured
 * target pose (measured with some arbitrary external tracking system).
 * We measure T_wa_ta.
 * We estimate T_w_i.
 * w: World frame of the estimator
 * wa: World frame of the external tracking system
 * i: Frame of the IMU which is tracked by the estimator
 * ta: Traget frame of the external tracking system. This frame must be ridigly coupled to the IMU frame.
 * We can additionally estimate the two offsets to the external measurements:
 * T_wa_w: World frame offset. If gravity aligned, you could use a confusion::FixedYawParameterization on this offset's orientation with GRAVITY_OPT off
 * T_i_ba: Target frame offset
 */
class PoseCost
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  PoseCost(PoseMeas* pose_meas)
      : pose_meas_(pose_meas) {}
  ~PoseCost() {};

  template <typename T>
  bool operator()(T const* t_w_i_, T const* q_w_i_,
                  T const* t_wa_w_, T const* q_wa_w_,
                  T const* t_i_ba_, T const* q_i_ba_, T* residual_) const;
 private:
  PoseMeas* pose_meas_;
};

/**
 * Measured from an external tracking system
 */
class PoseMeas : public confusion::UpdateMeasurement
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  PoseMeas(const double t, const confusion::Pose<double>& T_w_p,
           confusion::Pose<double>& T_p_i, const PoseMeasConfig& config,
           const int measurement_type = 0, int starting_state_param_index = 0)
      : confusion::UpdateMeasurement(measurement_type, t, "Pose", false), T_w_p_(T_w_p), T_p_i_(T_p_i),
        config_(config), starting_state_param_index_(starting_state_param_index) {}

  ~PoseMeas() {}

  bool createCostFunction(std::vector<confusion::Parameter>& stateParameters,
                          confusion::StaticParameterVector& staticParameterVector,
                          std::unique_ptr<ceres::CostFunction>& costFunctionPtr,
                          std::unique_ptr<ceres::LossFunction>& lossFunctionPtr,
                          std::vector<double*>& parameterDataVector,
                          std::vector<confusion::Parameter*>& linkedStateParameters,
                          std::vector<confusion::Parameter*>& linkedStaticParameters)
  {
    linkedStateParameters.push_back(&stateParameters[starting_state_param_index_]);
    linkedStateParameters.push_back(&stateParameters[starting_state_param_index_+1]);
    parameterDataVector.push_back(stateParameters[starting_state_param_index_].data_);
    parameterDataVector.push_back(stateParameters[starting_state_param_index_+1].data_);

    linkedStaticParameters.push_back(staticParameterVector.getParameter(T_p_i_.trans.data()));
    linkedStaticParameters.push_back(staticParameterVector.getParameter(T_p_i_.rot.coeffs().data()));
    parameterDataVector.push_back(T_p_i_.trans.data());
    parameterDataVector.push_back(T_p_i_.rot.coeffs().data());

    std::unique_ptr<ceres::CostFunction> costFunctionPtr_(
        new ceres::AutoDiffCostFunction<PoseCost, 6, 3, 4, 3, 4>(new PoseCost(this)));
    costFunctionPtr = std::move(costFunctionPtr_);

    return true;
  }

  int residualDimension() {return 6;}

  const confusion::Pose<double>& T_w_p() const {return T_w_p_;}
  const confusion::Pose<double>& T_p_i() const {return T_p_i_;}
  const PoseMeasConfig& config() const {return config_;}

 private:
  const confusion::Pose<double> T_w_p_; // Measured pose
  confusion::Pose<double>& T_p_i_;
  const PoseMeasConfig& config_;

  // Indicates the index of the state parameters which contains the position of the measured body pose.
  // It is assumed that the orientation is then the next parameter.
  const int starting_state_param_index_;
};

template <typename T>
bool PoseCost::operator()(T const* t_w_i_, T const* q_w_i_,
                          T const* t_p_i_, T const* q_p_i_, T* residual_) const
{
#ifdef COST_DEBUG
  std::cout << "Starting pose cost computation" << std::endl;
#endif

  Eigen::Matrix<T,3,1> t_w_i(t_w_i_);
  Eigen::Quaternion<T> q_w_i = Eigen::Map<const Eigen::Quaternion<T>>(q_w_i_);
  confusion::Pose<T> T_w_i(t_w_i, q_w_i);

  Eigen::Matrix<T,3,1> t_p_i(t_p_i_);
  Eigen::Quaternion<T> q_p_i = Eigen::Map<const Eigen::Quaternion<T>>(q_p_i_);
  confusion::Pose<T> T_p_i(t_p_i, q_p_i);

  // Get the estimated measurement
  confusion::Pose<T> T_w_p_est = T_w_i * T_p_i.inverse();

  // Compute the residuals
  confusion::VectorDistance(pose_meas_->T_w_p().trans.data(), T_w_p_est.trans.data(), residual_);
  confusion::QuatDistance(pose_meas_->T_w_p().rot, T_w_p_est.rot, residual_+3);

  residual_[0] *= T(pose_meas_->config().w_trans);
  residual_[1] *= T(pose_meas_->config().w_trans);
  residual_[2] *= T(pose_meas_->config().w_trans);
  residual_[3] *= T(pose_meas_->config().w_rot);
  residual_[4] *= T(pose_meas_->config().w_rot);
  residual_[5] *= T(pose_meas_->config().w_rot);

#ifdef COST_DEBUG
  std::cout << "Done PoseCost" << std::endl;

	Eigen::Matrix<double,6,1> res;
	confusion::getDoubles(residual_, 6, res.data());
	std::cout << "Pose cost = [" << res.transpose() << "]" << std::endl;
#endif

  return true;
}

} // namespace confusion

#endif //INCLUDE_CONFUSION_POSEMEAS_H
