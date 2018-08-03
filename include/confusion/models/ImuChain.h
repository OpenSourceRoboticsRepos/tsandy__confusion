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
#include "confusion/utilities/distances.h"
#include "confusion/utilities/rotation_utils.h"
#include "confusion/utilities/ceres_utils.h"
#include <deque>
#include <Eigen/Core>

#include "confusion/utilities/imu_utils.h"
#include "confusion/ProcessChain.h"

//todo Note that we assume that the error weighting is constant local to the current parameter values! Should investigate this further...
//A complicated structure is required here to support different type ceres cost
//functions depending on whether the gravity direction attitude is being estimated
//while using a common cost function evaluator function.

class ImuChain;

bool evaluateImuChainCost(ImuChain* imuChain, double const* const* x,
		double* residuals, double** jacobians);

class ImuChainCostFuntion : public ceres::SizedCostFunction<15,3,4,3,3,3,3,4,3,3,3> {
public:
	ImuChainCostFuntion(ImuChain* imuChain): imuChain_(imuChain) { }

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
            double** jacobians) const {
		return evaluateImuChainCost(imuChain_, parameters, residuals, jacobians);
	}

	ImuChain* imuChain_;
};

class ImuChainCostFuntionOptGravity : public ceres::CostFunction {
public:
	ImuChainCostFuntionOptGravity(ImuChain* imuChain): imuChain_(imuChain) {
		//We have to use a dynamically sized cost function here because we require 11 parameters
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
		param_sizes->push_back(2); //gravity_roll_pitch

		//Set the number of residuals
		set_num_residuals(15);
	}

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
            double** jacobians) const {
		return evaluateImuChainCost(imuChain_, parameters, residuals, jacobians);
	}

	ImuChain* imuChain_;
};

/**
 * This class is an error term for a chain of IMU measurements between two state instances.
 * The state is: [w_pos_i, w_quat_i, w_linVel_i, accelBias, gyroBias].
 * It assumes that the IMU state appears
 * at the front of the state vector. If this is not the case, a derived version
 * can be created with a derived initialize() function.
 */
class ImuChain : public ProcessChain {
public:
	/**
	 * Constructor
	 * @param optGravity Set true when the roll and pitch of the gravity vector are used as optimized parameters.
	 * 		When false, the world reference frame must be aligned with gravity.
	 */
	ImuChain(bool optGravity = true, int startingStateParamIndex = 0):
		ProcessChain("IMU",false), optGravity_(optGravity) { }

	~ImuChain() {}

	bool createCostFunction(std::vector<ParameterBase>& startStateParameters,
			std::vector<ParameterBase>& endStateParameters,
			StaticParameterVector& staticParameterVector,
			std::unique_ptr<ceres::CostFunction>& costFunctionPtr,
			std::unique_ptr<ceres::LossFunction>& lossFunctionPtr,
			std::vector<double*>& parameterDataVector,
			std::vector<ParameterBase*>& linkedStartStateParameters,
			std::vector<ParameterBase*>& linkedEndStateParameters,
			std::vector<ParameterBase*>& linkedStaticParameters) {
		auto firstMeasPtr = std::dynamic_pointer_cast<ImuMeas>(measurements_.front());

		//This selects whether the end-effector or the base component of the state is effected
		//todo Make this more general by passing a first state parameter index?
		if (measurements_.front()->measType() == 0) {
			linkedStartStateParameters.push_back(&startStateParameters[0]);
			linkedStartStateParameters.push_back(&startStateParameters[1]);
			linkedStartStateParameters.push_back(&startStateParameters[2]);
			linkedStartStateParameters.push_back(&startStateParameters[3]);
			linkedStartStateParameters.push_back(&startStateParameters[4]);

			linkedEndStateParameters.push_back(&endStateParameters[0]);
			linkedEndStateParameters.push_back(&endStateParameters[1]);
			linkedEndStateParameters.push_back(&endStateParameters[2]);
			linkedEndStateParameters.push_back(&endStateParameters[3]);
			linkedEndStateParameters.push_back(&endStateParameters[4]);

			parameterDataVector.push_back(startStateParameters[0].data_);
			parameterDataVector.push_back(startStateParameters[1].data_);
			parameterDataVector.push_back(startStateParameters[2].data_);
			parameterDataVector.push_back(startStateParameters[3].data_);
			parameterDataVector.push_back(startStateParameters[4].data_);
			parameterDataVector.push_back(endStateParameters[0].data_);
			parameterDataVector.push_back(endStateParameters[1].data_);
			parameterDataVector.push_back(endStateParameters[2].data_);
			parameterDataVector.push_back(endStateParameters[3].data_);
			parameterDataVector.push_back(endStateParameters[4].data_);
		}
		else {
			linkedStartStateParameters.push_back(&startStateParameters[5]);
			linkedStartStateParameters.push_back(&startStateParameters[6]);
			linkedStartStateParameters.push_back(&startStateParameters[7]);
			linkedStartStateParameters.push_back(&startStateParameters[8]);
			linkedStartStateParameters.push_back(&startStateParameters[9]);

			linkedEndStateParameters.push_back(&endStateParameters[5]);
			linkedEndStateParameters.push_back(&endStateParameters[6]);
			linkedEndStateParameters.push_back(&endStateParameters[7]);
			linkedEndStateParameters.push_back(&endStateParameters[8]);
			linkedEndStateParameters.push_back(&endStateParameters[9]);

			parameterDataVector.push_back(startStateParameters[5].data_);
			parameterDataVector.push_back(startStateParameters[6].data_);
			parameterDataVector.push_back(startStateParameters[7].data_);
			parameterDataVector.push_back(startStateParameters[8].data_);
			parameterDataVector.push_back(startStateParameters[9].data_);
			parameterDataVector.push_back(endStateParameters[5].data_);
			parameterDataVector.push_back(endStateParameters[6].data_);
			parameterDataVector.push_back(endStateParameters[7].data_);
			parameterDataVector.push_back(endStateParameters[8].data_);
			parameterDataVector.push_back(endStateParameters[9].data_);
		}

		if (optGravity_) {
			linkedStaticParameters.push_back(
					staticParameterVector.getParameter(firstMeasPtr->gravity_rot_.data()));
			parameterDataVector.push_back(firstMeasPtr->gravity_rot_.data());
		}

		if (firstMeasPtr->imuCalibration_.imu_use_loss_func) {
			std::unique_ptr<ceres::LossFunction> lossFunctionPtr_(new ceres::CauchyLoss(firstMeasPtr->imuCalibration_.imu_loss_coeff));
			lossFunctionPtr = std::move(lossFunctionPtr_);
		}
		else
			lossFunctionPtr.reset();

		if (optGravity_) {
			std::unique_ptr<ceres::CostFunction> constFunctionPtr_(new ImuChainCostFuntionOptGravity(this));
			costFunctionPtr = std::move(constFunctionPtr_);
		}
		else {
			std::unique_ptr<ceres::CostFunction> constFunctionPtr_(new ImuChainCostFuntion(this));
			costFunctionPtr = std::move(constFunctionPtr_);
		}

		return true;
	}

	int residualDimension() { return 15; }

//protected:
	const bool optGravity_;
	const int startingStateParamIndex_;
};

#include "confusion/models/impl/ImuChain.h"

#endif // CONFUSION_IMU_CHAIN_H_
