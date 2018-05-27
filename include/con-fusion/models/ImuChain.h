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

#ifndef CONFUSION_IMU_CHAIN_H_
#define CONFUSION_IMU_CHAIN_H_

#include "ceres/ceres.h"
//#include "con-fusion/utilities/ImuMeas.h"
#include "con-fusion/utilities/distances.h"
//#include "con-fusion/utilities/imu_utils.h"
#include "con-fusion/utilities/rotation_utils.h"
#include "con-fusion/utilities/ceres_utils.h"
#include <deque>
#include <Eigen/Core>

#include "con-fusion/utilities/imu_utils.h"
#include "con-fusion/MeasurementBase.h"

//Used to optimize ImuStates. The orientation of the gravity vector is optimized as well.
//The state is: [w_p_i, w_q_i, w_v_i, b_a, b_g]
//todo Note that we assume that the error weighting is constant local to the current parameter values! Should investigate this further...

/**
 * This class is an error term for a chain of IMU measurements between two state instances
 */
class ImuChain : public ceres::CostFunction, public ProcessChain {
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

	/**
	 * Constructor
	 * @param imu_meas_start Iterator pointing to the first imu measurement. This should be the last measurement before t0.
	 * @param imu_meas_end Iterator pointing to the last imu measurement. This should be the last measurement before t1.
	 * @param t0_ Start time
	 * @param t1_ End time
	 * @param cov_imu_nominal_ Covariance of an imu measurement, ordered [w, a, bg, ba]
	 * @param g_w_ Gravity vector, expressed in the world frame
	 */
	ImuChain(bool optGravity = true): optGravity_(optGravity) {
		//Set the parameter block sizes
		//[p0,q0,v0,p1,q1,v1,ba,bg,gr]
		std::vector<int>* param_sizes = mutable_parameter_block_sizes();
		param_sizes->push_back(3); //p0
		param_sizes->push_back(4); //q0
		param_sizes->push_back(3); //v0
		param_sizes->push_back(3); //ba0
		param_sizes->push_back(3); //bg0
		param_sizes->push_back(3); //p1
		param_sizes->push_back(4); //q1
		param_sizes->push_back(3); //v1
		param_sizes->push_back(3); //ba1
		param_sizes->push_back(3); //bg1
		
		if (optGravity_)
			param_sizes->push_back(2); //gravity_roll_pitch

		//Set the number of residuals
		set_num_residuals(15);

		name_ = "IMU";
	}

	~ImuChain() {}

	/**
	 * Compute the error. This also computed the analytical Jacobians. See the Ceres
	 * documentation for AnalyticalCostFunction for implementation details. NOTE:
	 * The cost function assumes that the cist weighting (i.e. the stiffness matrix)
	 * is constant. This is not true, but seems to be a sufficiently good approximation.
	 * @param parameters
	 * @param residuals
	 * @param jacobians
	 * @return
	 */
	bool Evaluate(double const* const* parameters,
            double* residuals,
            double** jacobians) const;

	//todo Keep the user from modifying this once it is initialized?
	virtual void initialize() {
		if (measurements_.size() < 2)
			std::cout << "Calling initialize without less than two measurements in the ImuChain! "
				"Unsupported functionality! ti=" << ti_ << ", tj=" << tj_ << std::endl;

		if (xi_parameters_->empty()) {
			std::cout << "xi_parameters are empty for an ImuChain!?" << std::endl;
		}
		if (xj_parameters_->empty()) {
			std::cout << "xj_parameters are empty for an ImuChain!?" << std::endl;
		}

		auto firstMeasPtr = std::dynamic_pointer_cast<ImuMeasC>(measurements_.front());
		
		if (optGravity_)
			staticParameterPointers_.push_back(firstMeasPtr->gravity_rot_.data());

		//This selects whether the end-effector or the base component of the state is effected
		if (measurements_.front()->measType_ == 0) {
			stateiParametersActive_ = {0,1,2,3,4};
			statejParametersActive_ = {0,1,2,3,4};

			x_data_.push_back((*xi_parameters_)[0].data_);
			x_data_.push_back((*xi_parameters_)[1].data_);
			x_data_.push_back((*xi_parameters_)[2].data_);
			x_data_.push_back((*xi_parameters_)[3].data_);
			x_data_.push_back((*xi_parameters_)[4].data_);
			x_data_.push_back((*xj_parameters_)[0].data_);
			x_data_.push_back((*xj_parameters_)[1].data_);
			x_data_.push_back((*xj_parameters_)[2].data_);
			x_data_.push_back((*xj_parameters_)[3].data_);
			x_data_.push_back((*xj_parameters_)[4].data_);
		}
		else {
			stateiParametersActive_ = {5,6,7,8,9};
			statejParametersActive_ = {5,6,7,8,9};

			x_data_.push_back((*xi_parameters_)[5].data_);
			x_data_.push_back((*xi_parameters_)[6].data_);
			x_data_.push_back((*xi_parameters_)[7].data_);
			x_data_.push_back((*xi_parameters_)[8].data_);
			x_data_.push_back((*xi_parameters_)[9].data_);
			x_data_.push_back((*xj_parameters_)[5].data_);
			x_data_.push_back((*xj_parameters_)[6].data_);
			x_data_.push_back((*xj_parameters_)[7].data_);
			x_data_.push_back((*xj_parameters_)[8].data_);
			x_data_.push_back((*xj_parameters_)[9].data_);
		}
		
		if (optGravity_)
			x_data_.push_back(firstMeasPtr->gravity_rot_.data());

		use_loss_function_ = firstMeasPtr->imuCalibration_.imu_use_loss_func;
		loss_coeff_ = firstMeasPtr->imuCalibration_.imu_loss_coeff;

		initialized_ = true;
	}

	bool addCostToProblem(ceres::Problem* problem, ceres::ResidualBlockId& residualId) {
		if (!initialized_) {
			std::cout << "ImuChain is not yet initialized and addCostToProblem was called!" << std::endl;
			return false;
		}

		if (!use_loss_function_) {
			residualId = problem->AddResidualBlock(this, NULL, x_data_);
		}
		else {
			residualId = problem->AddResidualBlock(this, new ceres::CauchyLoss(loss_coeff_), x_data_);
		}

		return true;
	}

	int residualDimension() { return 15; }

	void derivedReset() {
		x_data_.clear();
	}

protected:
	bool optGravity_;

	std::vector<double*> x_data_; //This is passed to Ceres before optimization
	bool use_loss_function_;
	double loss_coeff_;
};

#include "con-fusion/models/impl/ImuChain.h"



#endif // CONFUSION_IMU_CHAIN_H_
