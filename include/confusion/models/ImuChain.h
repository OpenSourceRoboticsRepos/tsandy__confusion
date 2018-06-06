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
//#include "confusion/utilities/ImuMeas.h"
#include "confusion/utilities/distances.h"
//#include "confusion/utilities/imu_utils.h"
#include "confusion/utilities/rotation_utils.h"
#include "confusion/utilities/ceres_utils.h"
#include <deque>
#include <Eigen/Core>

#include "confusion/utilities/imu_utils.h"
#include "confusion/MeasurementBase.h"

//todo Note that we assume that the error weighting is constant local to the current parameter values! Should investigate this further...

/**
 * This class is an error term for a chain of IMU measurements between two state instances.
 * The state is: [w_pos_i, w_quat_i, w_linVel_i, accelBias, gyroBias].
 * It assumes that the IMU state appears
 * at the front of the state vector. If this is not the case, a derived version
 * can be created with a derived initialize() function.
 */
class ImuChain : public ceres::CostFunction, public ProcessChain {
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

	/**
	 * Constructor
	 * @param optGravity Set true when the roll and pitch of the gravity vector are used as optimized parameters.
	 * 		When false, the world reference frame must be aligned with gravity.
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
	 * Compute the error. This also computes the analytical Jacobians. See the Ceres
	 * documentation for AnalyticalCostFunction for implementation details. NOTE:
	 * The cost function assumes that the cost weighting (i.e. the stiffness matrix)
	 * is constant. This seems to be a sufficiently good approximation.
	 * @param parameters
	 * @param residuals
	 * @param jacobians
	 * @return
	 */
	bool Evaluate(double const* const* parameters,
            double* residuals,
            double** jacobians) const;

	/**
	 * This is called internally be ConFusion once a complete set of measurements between
	 * two states has been received. It links the cost function with the appropriate
	 * optimized parameters. The user should create a derived version if the IMU
	 * portion of the state is not at the front of the state vector.
	 */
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

	/**
	 * This is called internally by ConFusion to add the associated cost function
	 * to the optimization problem
	 *
	 * \param problem Pointer to the Ceres problem being built
	 * \param residualId return the id number of the error function within Ceres
	 */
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

#include "confusion/models/impl/ImuChain.h"



#endif // CONFUSION_IMU_CHAIN_H_
