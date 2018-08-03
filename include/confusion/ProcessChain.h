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

#ifndef INCLUDE_CONFUSION_PROCESSCHAIN_H_
#define INCLUDE_CONFUSION_PROCESSCHAIN_H_

#include <memory>
#include <deque>
#include <string>
#include "confusion/ParameterBase.h"
#include "confusion/StaticParameterVector.h"

/**
 * Base class for process measurements. This is typically just a bin for the
 * measurement data and references to any relevant calibration data, with the
 * sensor model / cost function implemented in the corresponding ProcessChain.
 */
class ProcessMeasurement {
public:
	/**
	 * Base class constructor
	 *
	 * @param measType The integer identifier for the measurement type.
	 * @param t The timestamp for the measurement
	 */
	ProcessMeasurement(int measType, double t): measType_(measType), t_(t) { }
	virtual ~ProcessMeasurement() { }

	const int measType() const { return measType_; }
	const double t() const { return t_; }

protected:
	int measType_; ///< Measurement index identifier
	double t_; ///< Timestamp
};

//Process meas cost functions are always built from a chain of process measurements linking two states
/**
 * The base class for a chain of process measurements linking two states.
 */
class ProcessChain {
	friend class StateBase;
	friend class ConFusor;
	friend class BatchFusor;
	friend class Diagram;
public:
	/**
	 * The constructor is empty so that the ProcessChains can be created within
	 * the StateBase constructor before any measurements have been received and
	 * before the sensor fusion problem has been set up.
	 */
	ProcessChain(std::string name, bool dynamicParameters):
		name_(name), dynamicParameters_(dynamicParameters) { }

	virtual ~ProcessChain() { }

	//The user should create the cost function and fill in the stateParametersActive_ and staticParameterPointers_
	//Return true when the cost function was successfully created
	//Only called once, then the cost function is held until destruction
	virtual bool createCostFunction(std::vector<ParameterBase>& startStateParameters,
			std::vector<ParameterBase>& endStateParameters,
			StaticParameterVector& staticParameterVector,
			std::unique_ptr<ceres::CostFunction>& costFunctionPtr,
			std::unique_ptr<ceres::LossFunction>& lossFunctionPtr,
			std::vector<double*>& parameterDataVector,
			std::vector<ParameterBase*>& linkedStartStateParameters,
			std::vector<ParameterBase*>& linkedEndStateParameters,
			std::vector<ParameterBase*>& linkedStaticParameters) = 0;

	/**
	 * @brief Assign the state and static parameters to the process chain,
	 *
	 * This is called by the MeasurementManager once a complete set of process measurements
	 * between two state instances have been received.
	 *
	 * @param xi_parameters The parameters of the state at the front end of the
	 * process chain.
	 * @param ti The time of the state at the front end of the process chain.
	 * @param xj_parameters The parameters of the state at the back end of the
	 * process chain.
	 * @param tj The time of the state at the back end of the process chain.
	 * @param staticParameterVector The static parameters in the sensor fusion problem.
	 */
	void assignTimes(double tStart, double tEnd) {
		tStart_ = tStart;
		tEnd_ = tEnd;
		ready_ = true;
	}

	/**
	 * The dimension of the residual function.
	 */
	virtual int residualDimension() = 0;

	/**
	 * Sanity checks for the process chain. Return false if a problem is detected.
	 */
	virtual bool check() {
		bool res = true;

		if (initialized_) {
			if (linkedStartStateParameters_.empty()) {
				std::cout << "ERROR: Process chain does not have any state parameters assigned to the starting state!" << std::endl;
				res = false;
			}
			if (linkedEndStateParameters_.empty()) {
				std::cout << "ERROR: Process chain does not have any state parameters assigned to the trailing state!" << std::endl;
				res = false;
			}

			//Check for process measurement at or before the leading state
			if (!measurements_.empty()) { //We allow there to be no associated process measurements to support purely random walk process models
				if (measurements_.front()->t() > tStart()) {
					std::cout << "WARNING: There is no process measurement at or before the leading state at t=" << tStart() <<
							"; t_process_front=" << measurements_.front()->t() << std::endl;
				}
				if (measurements_.size() > 1 && measurements_[1]->t() <= tStart_) {
					std::cout << "ERROR: There are too many process measurements at or before the leading state at t=" << tStart() << std::endl;
					res = false;
				}

				//Check for process measurements coming at or after the following state
				if (measurements_.back()->t() >= tEnd()) {
					std::cout << "ERROR: ProcessChain has a measurement following the trailing state! "
							"t_state=" << tEnd() << ". t_meas_back=" << measurements_.back()->t() << std::endl;
					res = false;
				}
			}

			if (linkedStartStateParameters_.size() + linkedEndStateParameters_.size() +
					linkedStaticParameters_.size() != parameterDataVector_.size()) {
				std::cout << "ERROR in ProcessChain! Mismatch between "
						" the number of linked parameters and parameter blocks!" << std::endl;
			}
		}

		return res;
	}

	//todo Make these protected? They are accessed by at least StateBase and StateVector
	std::deque<std::shared_ptr<ProcessMeasurement>> measurements_; ///< The process measurements that make up the process chain

	const double tStart() const { return tStart_; }
	const double tEnd() const { return tEnd_; }
	const bool initialized() const { return initialized_; }
	const bool ready() const { return ready_; }

	//todo Assign a measType in here?

protected:

	/**
	 * @brief Add the associated cost function to the optimization problem. This
	 * will be called every time the MHE problem is built and solved.
	 *
	 * @param problem A pointer to the underlying Ceres problem
	 * @return The residual id of the associated residual function. This is then used by the ConFusor during state marginalization.
	 */
	 bool addCostToProblem(ceres::Problem* problem,
			std::vector<ParameterBase>& startStateParameters,
			std::vector<ParameterBase>& endStateParameters,
			StaticParameterVector& staticParameterVector,
			ceres::ResidualBlockId& residualBlockId) {
		if (dynamicParameters_ || !initialized_) {
			costFunctionPtr_.reset();
			lossFunctionPtr_.reset();
			parameterDataVector_.clear();
			linkedStartStateParameters_.clear();
			linkedEndStateParameters_.clear();
			linkedStaticParameters_.clear();
			if (createCostFunction(startStateParameters, endStateParameters, staticParameterVector,
					costFunctionPtr_, lossFunctionPtr_, parameterDataVector_,
					linkedStartStateParameters_, linkedEndStateParameters_, linkedStaticParameters_)) {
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

				if (linkedStartStateParameters_.empty()) {
					std::cout << "ERROR: createCostFunction returned true but there"
						" are no state parameters linked to the start of the process chain!" << std::endl;
					return false;
				}

				if (linkedEndStateParameters_.empty()) {
					std::cout << "ERROR: createCostFunction returned true but there"
						" are no state parameters linked to the end of the process chain!" << std::endl;
					return false;
				}

				initialized_ = true;
			}
		}

		//Add the cost function to the problem
		//Note that we assume that a Dynamic ceres cost function type is not used unless there are more than 10 associated parameters
		int numParams = parameterDataVector_.size();
		if (dynamicParameters_ || numParams > 10)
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
		for (auto& param: linkedStartStateParameters_)
			param->active_ = true;
		for (auto& param: linkedEndStateParameters_)
			param->active_ = true;
		for (auto& param: linkedStaticParameters_)
			param->active_ = true;

		return true;
	}

	/**
	 * @brief Reset the process chain. This is used when a state is reset after stopping tracking.
	 */
	void reset() {
		measurements_.clear();
		initialized_ = false;
		linkedStartStateParameters_.clear();
		linkedEndStateParameters_.clear();
		linkedStaticParameters_.clear();
		costFunctionPtr_.reset();
		lossFunctionPtr_.reset();
		parameterDataVector_.clear();

		derivedReset();
	}

	/**
	 * This should reset any internal memory in the derived ProcessChain when reset() is called.
	 */
	virtual void derivedReset() { };



	std::vector<ParameterBase*> linkedStartStateParameters_; ///< Pointer to the state parameter vector for the associated state
	std::vector<ParameterBase*> linkedEndStateParameters_; ///< Pointer to the state parameter vector for the associated state
	std::vector<ParameterBase*> linkedStaticParameters_; ///< Vector of pointers to the linked StaticParameters.
												   ///< This is populated internally by ConFusion using the staticParameterPointers_.

	std::unique_ptr<ceres::CostFunction> costFunctionPtr_; ///< Shared pointer to the underlying cost function. The measurement classes hold ownership to the cost function so that it can potentially be reused of multiple sensor fusion problems
	std::unique_ptr<ceres::LossFunction> lossFunctionPtr_;
	std::vector<double*> parameterDataVector_;

private:
	double tStart_ = 0.0; ///< The timestamp of the state at the front end of the process chain.
	double tEnd_ = 0.0; ///< The timestamp of the state at the back end of the process chain.
	std::string name_; ///< Name assigned to the measurement type. This is only used for printing and for the automatically generated MHE diagrams
	bool dynamicParameters_; ///< If true, the parameters assigned to the class can be changed after the cost function is build the first time.
	bool initialized_ = false; ///< Indicates if the measurement should be used for optimization. If this is false, it won't be used in the ConFusor.
							   ///< This can be set by false by the user to ignore certain measurements when desired.
	bool ready_ = false; ///< This is set true once all of the ProcessMeasurements have been added and the start and end times have been assigned.
};


#endif /* INCLUDE_CONFUSION_PROCESSCHAIN_H_ */
