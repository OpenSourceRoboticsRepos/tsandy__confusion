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

#ifndef INCLUDE_CONFUSION_POSITIONMEAS_H
#define INCLUDE_CONFUSION_POSITIONMEAS_H

#include "confusion/UpdateMeasurement.h"
#include "confusion/utilities/Pose.h"
#include "confusion/models/PoseMeas.h"

namespace confusion {

class PositionMeas;

/**
 * Computes an error between the estimated target position (extracted from the state) and the measured
 * target position (measured with some arbitrary external tracking system).
 * We measure t_wa_ba.
 * We estimate T_w_i.
 * w: World frame of the estimator
 * wa: World frame of the external tracking system
 * i: Frame of the IMU which is tracked by the estimator
 * ba: Target point of the external tracking system. This must be ridigly coupled to the IMU
 * frame.
 * We can additionally estimate the two offsets to the external measurements:
 * T_w_wa: World frame offset. If gravity aligned, you could use a
 * confusion::FixedYawParameterization on this offset's orientation with GRAVITY_OPT off
 * t_i_ba: Target position offset
 */
class PositionCost {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  PositionCost(PositionMeas* pose_meas) : positionMeas_(pose_meas) {}
  ~PositionCost(){};

  template <typename T>
  bool operator()(T const* t_w_i_, T const* q_w_i_, T const* t_w_wa_, T const* q_w_wa_,
                  T const* t_i_ba_, T* residual_) const;

 private:
  PositionMeas* positionMeas_;
};

/**
 * Measurement from an external tracking system
 */
class PositionMeas : public confusion::UpdateMeasurement {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  PositionMeas(const double t, const std::string &referenceFrameName,
           Eigen::Vector3d& t_imu_sensor, const Eigen::Vector3d& t_wa_ba,
           const PoseMeasConfig& config, const int measurement_type = 0,
           int starting_state_param_index = 0)
      : confusion::UpdateMeasurement(measurement_type, t, "Position", false),
        t_imu_sensor_(t_imu_sensor),
        t_wa_ba_(t_wa_ba),
        config_(config),
        starting_state_param_index_(starting_state_param_index) {
    setReferenceFrameName(referenceFrameName);
  }

  void setReferenceFrameName(const std::string &referenceFrameName) {
    // Make sure the reference name doesn't start with a slash
    if (referenceFrameName.at(0) == '/') {
      referenceFrameName_ = referenceFrameName.substr(1);
    }
    else {
      referenceFrameName_ = referenceFrameName;
    }
  }

  void assignExternalReferenceFrame(std::shared_ptr<confusion::Pose<double>> erf) {
    if (T_w_ref_ptr_) {
      std::cout << "ERROR: Trying to assign an externalReferenceFrame to a PositionMeas that already "
                   "has one assigned to it!"
                << std::endl;
      return;
    }
    T_w_ref_ptr_ = erf;
  }

  ~PositionMeas() {}

  bool createCostFunction(std::unique_ptr<ceres::CostFunction> &costFunctionPtr,
                          std::unique_ptr<ceres::LossFunction> &lossFunctionPtr,
                          std::vector<size_t> &stateParameterIndexVector,
                          std::vector<double *> &staticParameterDataVector) {
    stateParameterIndexVector.push_back(0);
    stateParameterIndexVector.push_back(1);

    staticParameterDataVector.push_back(T_w_ref_ptr_->trans.data());
    staticParameterDataVector.push_back(T_w_ref_ptr_->rot.coeffs().data());
    staticParameterDataVector.push_back(t_imu_sensor_.data());

    std::unique_ptr<ceres::CostFunction> costFunctionPtr_(
        new ceres::AutoDiffCostFunction<PositionCost, 3, 3, 4, 3, 4, 3>(new PositionCost(this)));
    costFunctionPtr = std::move(costFunctionPtr_);

    if (!config_.useLossFunction)
      lossFunctionPtr.reset();
    else {
      std::unique_ptr<ceres::LossFunction> lossFunctionPtr_(
          new ceres::HuberLoss(config_.lossCoefficient));
      lossFunctionPtr = std::move(lossFunctionPtr_);
    }

    return true;
  }

//  Eigen::Vector3d getMeasuredImuPosition() {
//    if (!T_w_ref_ptr_) {
//      std::cout << "ERROR: PositionMeas::getMeasuredImuPose called with invalid T_w_ref_ptr_!"
//                << std::endl;
//      return Eigen::Vector3d::Zero();
//    }
//    return (*T_w_ref_ptr_) * T_wa_ba_ * t_imu_sensor_.inverse();
//  }

  int residualDimension() { return 6; }

  const Eigen::Vector3d& t_wa_ba() const { return t_wa_ba_; }
  const Eigen::Vector3d& t_imu_sensor() const { return t_imu_sensor_; }
  const PoseMeasConfig& config() const { return config_; }
  const std::string& referenceFrameName() const { return referenceFrameName_; }

 private:
  // Name of the reference frame. Used to link the measurement to the correct external frame offset.
  std::string referenceFrameName_;
  // Measured pose
  const Eigen::Vector3d t_wa_ba_;
  // Target frame offset to IMU (only used to set the address of the parameters internally)
  Eigen::Vector3d& t_imu_sensor_;
  bool optimize_scale_ = false;
  // Calibrations
  const PoseMeasConfig& config_;

  std::shared_ptr<confusion::Pose<double>> T_w_ref_ptr_;

  // Indicates the index of the state parameters which contains the position of the measured body
  // pose.
  // The orientation must then be the next parameter.
  const int starting_state_param_index_;
};

template <typename T>
bool PositionCost::operator()(T const* t_w_i_, T const* q_w_i_, T const* t_w_wa_, T const* q_w_wa_,
                          T const* t_i_ba_, T* residual_) const {
#ifdef COST_DEBUG
  std::cout << "Starting pose cost computation" << std::endl;
#endif

  Eigen::Matrix<T, 3, 1> t_w_i(t_w_i_);
  Eigen::Quaternion<T> q_w_i(q_w_i_);
  confusion::Pose<T> T_w_i(t_w_i, q_w_i);

  Eigen::Matrix<T, 3, 1> t_w_wa(t_w_wa_);
  Eigen::Quaternion<T> q_w_wa(q_w_wa_);
  confusion::Pose<T> T_w_wa(t_w_wa, q_w_wa);

  Eigen::Matrix<T, 3, 1> t_i_ba(t_i_ba_);

  // Get the estimated measurement
  Eigen::Matrix<T, 3, 1> t_wa_ba_est = T_w_wa.inverse() * T_w_i * t_i_ba;
  // T_wa_ba_est.print("T_wa_ba_est");
  // positionMeas_->T_wa_ba().print("T_wa_ba");

  // Compute the residual
  confusion::VectorDistance(positionMeas_->t_wa_ba().data(), t_wa_ba_est.data(), residual_);

  residual_[0] *= T(positionMeas_->config().w_trans);
  residual_[1] *= T(positionMeas_->config().w_trans);
  residual_[2] *= T(positionMeas_->config().w_trans);

#ifdef COST_DEBUG
  std::cout << "Done PositionCost" << std::endl;

  Eigen::Matrix<double, 3, 1> res;
  confusion::getDoubles(residual_, 3, res.data());
  std::cout << "Position cost = [" << res.transpose() << "]" << std::endl;
#endif

  return true;
}

}  // namespace confusion

#endif  // INCLUDE_CONFUSION_POSITIONMEAS_H
