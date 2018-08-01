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

#ifndef INCLUDE_CONFUSION_UPDATEMEASUREMENT_H_
#define INCLUDE_CONFUSION_UPDATEMEASUREMENT_H_

#include <memory>
#include <deque>
#include <string>
#include <ceres/ceres.h>
#include "confusion/ParameterBase.h"
#include "confusion/StaticParameterVector.h"

/**
 * The base class for update measurements (i.e. measurements which provide information
 * about the value of the parameters of a single state instance)
 */
class UpdateMeasurementBase {

	friend class StateBase;
	friend class Diagram;

public:
	/**
	 * Base class constructor
	 *
	 * @param measType The integer identifier for the measurement type.
	 * @param t The timestamp for the measurement
	 */
	UpdateMeasurementBase(int measType, double t, std::string name):
		measType_(measType), t_(t), name_(name) { }

	virtual ~UpdateMeasurementBase() { }

	/**
	 * @brief Add the associated cost function to the optimization problem. This
	 * will be called every time the MHE problem is built and solved.
	 *
	 * @param problem A pointer to the underlying Ceres problem
	 * @return The residual id of the associated residual function. This is then used by the ConFusor during state marginalization.
	 */
	virtual bool addCostToProblem(ceres::Problem* problem,
			std::vector<ParameterBase>& stateParameters,
			StaticParameterVector& staticParameterVector,
			ceres::ResidualBlockId& residualBlockId) = 0;

	/**
	 * The derived update measurement class must specify its associated residual size.
	 */
	virtual int residualDimension() = 0;

	/**
	 * Perform sanity checks on the measurement setup
	 *
	 * @return Return false if a problem is identified
	 */
	bool check() {
		bool res = true;

		if (initialized_) {
			if (linkedStateParameters_.empty()) {
				std::cout << "ERROR: Update measurement at t=" << t_ <<
					" does not have any state parameters assigned to it!" << std::endl;
				res = false;
			}
		}

		if (!checkDerived())
			res = false;

		return res;
	}

	/**
	 * Evaluate the underlying cost function for use outside of the sensor fusion problem.
	 *
	 * @return The computed residual vector
	 */
	std::vector<double> evaluateResidual() {
		if (!initialized()) {
			std::cout << "The user requested to externally evaluate a cost function"
				" that has not yet been initialized!" << std::endl;
			return std::vector<double>();
		}
		std::vector<double> residual(residualDimension());
		costFunctionPtr_->Evaluate(parameterDataVector_.data(), residual.data(), nullptr);
		return residual;
	}

	/**
	 * User defined sanity checks
	 */
	virtual bool checkDerived() { return true; }

	const int measType() const { return measType_; }
	const double t() const { return t_; }
	const bool initialized() const { return initialized_; }

protected:
	bool initialized_ = false; ///< Indicates if the measurement should be used for optimization. If this is false, it won't be used in the ConFusor.
							   ///< This can be set by false by the user to ignore certain measurements when desired.

	std::vector<ParameterBase*> linkedStateParameters_; ///< Pointer to the state parameter vector for the associated state
	std::vector<ParameterBase*> linkedStaticParameters_; ///< Vector of pointers to the linked StaticParameters.
												   ///< This is populated internally by ConFusion using the staticParameterPointers_.

	std::unique_ptr<ceres::CostFunction> costFunctionPtr_; ///< Shared pointer to the underlying cost function. The measurement classes hold ownership to the cost function so that it can potentially be reused of multiple sensor fusion problems
	std::unique_ptr<ceres::LossFunction> lossFunctionPtr_;
	std::vector<double*> parameterDataVector_;

private:
	int measType_; ///< Measurement index identifier
	double t_; ///< Timestamp
	std::string name_ = ""; ///< Name assigned to the measurement type. This is only used for printing and for the automatically generated MHE diagrams
};

class UpdateMeasurement : public UpdateMeasurementBase {
public:
	UpdateMeasurement(int measType, double t, std::string name):
		UpdateMeasurementBase(measType, t, name) { }

	virtual ~UpdateMeasurement() { }

	//The user should create the cost function and fill in the stateParametersActive_ and staticParameterPointers_
	//Return true when the cost function was successfully created
	//Only called once, then the cost function is held until destruction
	virtual bool createCostFunction(std::vector<ParameterBase>& stateParameters,
			StaticParameterVector& staticParameterVector,
			std::unique_ptr<ceres::CostFunction>& costFunctionPtr,
			std::unique_ptr<ceres::LossFunction>& lossFunctionPtr,
			std::vector<double*>& parameterDataVector,
			std::vector<ParameterBase*>& linkedStateParameters,
			std::vector<ParameterBase*>& linkedStaticParameters) = 0;

	/**
	 * @brief Add the associated cost function to the optimization problem. This
	 * will be called every time the MHE problem is built and solved.
	 *
	 * @param problem A pointer to the underlying Ceres problem
	 * @return The residual id of the associated residual function. This is then used by the ConFusor during state marginalization.
	 */
	 bool addCostToProblem(ceres::Problem* problem,
			std::vector<ParameterBase>& stateParameters,
			StaticParameterVector& staticParameterVector,
			ceres::ResidualBlockId& residualBlockId) {
		if (!initialized_) {
			costFunctionPtr_.reset();
			lossFunctionPtr_.reset();
			parameterDataVector_.clear();
			linkedStateParameters_.clear();
			linkedStaticParameters_.clear();
			if (createCostFunction(stateParameters, staticParameterVector,
					costFunctionPtr_, lossFunctionPtr_, parameterDataVector_,
					linkedStateParameters_, linkedStaticParameters_)) {
				if (!costFunctionPtr_) {
					std::cout << "ERROR: createCostFunction returned true but the"
						" cost function was not created!" << std::endl;
					return false;
				}

				if (parameterDataVector_.empty()) {
					std::cout << "ERROR: createCostFunction returned true but the"
						" parameter vector is empty!" << std::endl;
					return false;
				}

				if (linkedStateParameters_.empty() && linkedStaticParameters_.empty()) {
					std::cout << "ERROR: createCostFunction returned true but there"
						" are no state or static parameters linked to the cost function!" << std::endl;
					return false;
				}

				initialized_ = true;
			}
		}

		//Add the cost function to the problem
		//Note that we assume that a Dynamic ceres cost function type is not used unless there are more than 10 associated parameters
		int numParams = parameterDataVector_.size();
		if (numParams > 10)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_);
		else if (numParams == 10)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2],
					parameterDataVector_[3], parameterDataVector_[4], parameterDataVector_[5],
					parameterDataVector_[6], parameterDataVector_[7], parameterDataVector_[8],
					parameterDataVector_[9]);
		else if (numParams == 9)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2],
					parameterDataVector_[3], parameterDataVector_[4], parameterDataVector_[5],
					parameterDataVector_[6], parameterDataVector_[7], parameterDataVector_[8]);
		else if (numParams == 8)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2],
					parameterDataVector_[3], parameterDataVector_[4], parameterDataVector_[5],
					parameterDataVector_[6], parameterDataVector_[7]);
		else if (numParams == 7)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2],
					parameterDataVector_[3], parameterDataVector_[4], parameterDataVector_[5],
					parameterDataVector_[6]);
		else if (numParams == 6)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2],
					parameterDataVector_[3], parameterDataVector_[4], parameterDataVector_[5]);
		else if (numParams == 5)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2],
					parameterDataVector_[3], parameterDataVector_[4]);
		else if (numParams == 4)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2],
					parameterDataVector_[3]);
		else if (numParams == 3)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1], parameterDataVector_[2]);
		else if (numParams == 2)
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0], parameterDataVector_[1]);
		else
			residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
					parameterDataVector_[0]);

		//Active the linked state and static parameters
		for (auto& param: linkedStateParameters_)
			param->active_ = true;
		for (auto& param: linkedStaticParameters_)
			param->active_ = true;

		return true;
	}
};

class DynamicUpdateMeasurement : public UpdateMeasurementBase {
public:
	DynamicUpdateMeasurement(int measType, double t, std::string name):
		UpdateMeasurementBase(measType, t, name) { }

	virtual ~DynamicUpdateMeasurement() { }

	//The user should create the cost function and fill in the stateParametersActive_ and staticParameterPointers_
	//Return true when the cost function was successfully created
	//Only called once, then the cost function is held until destruction
	virtual bool createCostFunction(std::vector<ParameterBase>& stateParameters,
			StaticParameterVector& staticParameterVector,
			std::unique_ptr<ceres::CostFunction>& costFunctionPtr,
			std::unique_ptr<ceres::LossFunction>& lossFunctionPtr,
			std::vector<double*>& parameterDataVector,
			std::vector<ParameterBase*>& linkedStateParameters,
			std::vector<ParameterBase*>& linkedStaticParameters) = 0;

	/**
	 * @brief Add the associated cost function to the optimization problem. This
	 * will be called every time the MHE problem is built and solved.
	 *
	 * @param problem A pointer to the underlying Ceres problem
	 * @return The residual id of the associated residual function. This is then used by the ConFusor during state marginalization.
	 */
	 bool addCostToProblem(ceres::Problem* problem,
			std::vector<ParameterBase>& stateParameters,
			StaticParameterVector& staticParameterVector,
			ceres::ResidualBlockId& residualBlockId) {
		//todo Is the initialized flag needed here at all?
		initialized_ = false;

		costFunctionPtr_.reset();
		lossFunctionPtr_.reset();
		parameterDataVector_.clear();
		linkedStateParameters_.clear();
		linkedStaticParameters_.clear();
		if (createCostFunction(stateParameters, staticParameterVector,
				costFunctionPtr_, lossFunctionPtr_, parameterDataVector_,
				linkedStateParameters_, linkedStaticParameters_)) {
			if (!costFunctionPtr_) {
				std::cout << "ERROR: createCostFunction returned true but the"
					" cost function was not created!" << std::endl;
				return false;
			}

			if (parameterDataVector_.empty()) {
				std::cout << "ERROR: createCostFunction returned true but the"
					" parameter vector is empty!" << std::endl;
				return false;
			}

			if (linkedStateParameters_.empty() && linkedStaticParameters_.empty()) {
				std::cout << "ERROR: createCostFunction returned true but there"
					" are no state or static parameters linked to the cost function!" << std::endl;
				return false;
			}
		}

		//Add the cost function to the problem
		//Note that we assume that Dynamic ceres cost function types are used because the number of parameters can change over time
		residualBlockId = problem->AddResidualBlock(costFunctionPtr_.get(), lossFunctionPtr_.get(),
				parameterDataVector_);

		//Active the linked state and static parameters
		for (auto& param: linkedStateParameters_)
			param->active_ = true;
		for (auto& param: linkedStaticParameters_)
			param->active_ = true;

		initialized_ = true;

		return true;
	}

};

#endif /* INCLUDE_CONFUSION_UPDATEMEASUREMENT_H_ */
