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

#ifndef INCLUDE_CONFUSION_MEASUREMENTBASE_H_
#define INCLUDE_CONFUSION_MEASUREMENTBASE_H_

#include <memory>
#include <deque>
#include <string>
#include "con-fusion/ParameterBase.h"
#include "con-fusion/StaticParameterVector.h"

class ProcessMeasBase {
public:
	ProcessMeasBase(int measType, double t): measType_(measType), t_(t) { }
	virtual ~ProcessMeasBase() { }

	int measType_;
	double t_;
};

class UpdateMeasBase {
public:
	UpdateMeasBase(int measType, double t): measType_(measType), t_(t) { }
	virtual ~UpdateMeasBase() { }

	void assignParameters(std::vector<ParameterBase>* stateParameters,
			StaticParameterVector& staticParameterVector) {
		stateParameters_ = stateParameters;

		//Activate the state parameters linked to this measurement
		for (int p=0; p<stateParametersActive_.size(); ++p)
			(*stateParameters_)[stateParametersActive_[p]].active_ = true;

		//Link the static parameter data pointers to their ParameterBase objects
		for (int i=0; i<staticParameterPointers_.size(); ++i) {
			ParameterBase* param = staticParameterVector.getParameter(staticParameterPointers_[i]);
			if (param)
				staticParameters_.push_back(param);
			else
				std::cout << "ERROR: UpdateMeas couldn't find the static parameter at data pointer index " << i << std::endl;
		}
//std::cout << "Update measurement type " << measType_ << " at " << t_ << " linked to " << staticParameterPointers_.size() << " static parameters" << std::endl;

		initialize();
	}

	//todo Is this really needed?
	virtual void initialize() {
		initialized_ = true;
	}

	//todo Make a way for a user to report back a failure here? Return a nullptr?
	//But the user could just set the measurement as inactive by setting initialized to false instead?
	virtual ceres::ResidualBlockId addCostToProblem(ceres::Problem* problem) = 0;

	virtual int residualDimension() = 0;

	bool check() {
		bool res = true;

		if (initialized_) {
			if (!stateParameters_) {
				std::cout << "ERROR: Update measurement at t=" << t_ <<
					" does not have any state parameters assigned to it!" << std::endl;
				res = false;
			}
		}

		if (!checkDerived())
			res = false;

		return res;
	}

	virtual bool checkDerived() { return true; }

	int measType_;
	double t_;
	bool initialized_ = false; //If this is false, it won't be used in the optimization problem

	std::vector<ParameterBase>* stateParameters_ = nullptr;

	std::vector<double*> staticParameterPointers_;
	std::vector<ParameterBase*> staticParameters_;

	std::vector<int> stateParametersActive_; //This is used to communicate back to the state which parameters are constrained by this measurement.

	std::string name_ = "";

	//todo Also hold a loss function?
};

//Process meas cost functions are always built from a chain of process measurements linking two states
class ProcessChain {
public:
	ProcessChain() { }
	virtual ~ProcessChain() { }

	void assignParameters(std::vector<ParameterBase>* xi_parameters, double ti,
			std::vector<ParameterBase>* xj_parameters, double tj,
			StaticParameterVector& staticParameterVector) {
		xi_parameters_ = xi_parameters;
		ti_ = ti;
		xj_parameters_ = xj_parameters;
		tj_ = tj;

		initialize();

		//Activate the state parameters linked to this measurement
		for (int p=0; p<stateiParametersActive_.size(); ++p)
			(*xi_parameters_)[stateiParametersActive_[p]].active_ = true;
		for (int p=0; p<statejParametersActive_.size(); ++p)
			(*xj_parameters_)[statejParametersActive_[p]].active_ = true;

		//Link the static parameter data pointers to their ParameterBase objects
		for (int i=0; i<staticParameterPointers_.size(); ++i) {
			ParameterBase* param = staticParameterVector.getParameter(staticParameterPointers_[i]);
			if (param)
				staticParameters_.push_back(param);
			else
				std::cout << "ERROR: ProcessChain couldn't find the static parameter at data pointer index " << i << std::endl;
		}

//		std::cout << "Assigned parameters. t_meas_front=" << measurements_.front()->t_ <<
//				"; t_meas_back=" << measurements_.back()->t_ <<
//				"; t_state_before=" << ti << "; t_state_after=" << tj << std::endl;
//		std::cout << "xi_parameters[0][0]=" << (*xi_parameters_)[0].data_[0] <<
//				"; xj_parameters[0][0]=" << (*xj_parameters_)[0].data_[0] << std::endl;
	}

	virtual void initialize() {
		initialized_ = true;
	}

	virtual bool addCostToProblem(ceres::Problem* problem, ceres::ResidualBlockId& residualId) = 0;

	virtual int residualDimension() = 0;

	virtual bool check() {
		bool res = true;

		if (initialized_) {
			if (!xi_parameters_ || !xj_parameters_) {
				std::cout << "ERROR: Process chain does not have any state parameters assigned to it!" << std::endl;
				res = false;
			}

			if (staticParameterPointers_.size() != staticParameters_.size()) {
				std::cout << "ERROR: Mismatch in the static parameters for a process chain! "
						"staticParameterPointers_.size()=" << staticParameterPointers_.size() <<
						"staticParameters_.size()=" << staticParameters_.size() << std::endl;
				res = false;
			}

			if (stateiParametersActive_.empty()) {
				std::cout << "ERROR: There are no parameters from the starting state linked to a process chain??" << std::endl;
				res = false;
			}
			if (statejParametersActive_.empty()) {
				std::cout << "ERROR: There are no parameters from the following state linked to a process chain??" << std::endl;
				res = false;
			}

			if (measurements_.empty()) {
				//todo No warning here in case there is e.g. a naive motion model?
				std::cout << "WARNING: processChain contains no measurements?" << std::endl;
			}

			//Check for process measurement at or before the leading state
			if (measurements_.front()->t_ > ti_) {
				//todo Is this a real error? Or remove this check?
				std::cout << "WARNING: There is no process measurement at or before the leading state at t=" << ti_ <<
						"; t_process_front=" << measurements_.front()->t_ << std::endl;
			}
			if (measurements_[1]->t_ <= ti_) {
				//todo Is this a real error? Or remove this check?
				std::cout << "ERROR: There are too many process measurements at or before the leading state at t=" << ti_ << std::endl;
				res = false;
			}

			//Check for process measurements coming at or after the following state
			if (measurements_.back()->t_ >= tj_) {
				std::cout << "ERROR: ProcessChain has a measurement following the trailing state! "
						"t_state=" << tj_ << ". t_meas_back=" << measurements_.back()->t_ << std::endl;
				res = false;
			}
		}

		return res;
	}

	/**
	 * @brief Reset the process chain. This is used when a state is reset after stopping tracking.
	 */
	void reset() {
		measurements_.clear();
		xi_parameters_ = nullptr;
		xj_parameters_ = nullptr;
		staticParameterPointers_.clear();
		staticParameters_.clear();
		initialized_ = false;
		stateiParametersActive_.clear();
		statejParametersActive_.clear();

		derivedReset();
	}

	/**
	 * A derived implementation should be used to reset any memory in the derived ProcessChain.
	 */
	virtual void derivedReset() { };

	std::deque<std::shared_ptr<ProcessMeasBase>> measurements_;

	std::vector<ParameterBase>* xi_parameters_ = nullptr;
	std::vector<ParameterBase>* xj_parameters_ = nullptr;

	std::vector<double*> staticParameterPointers_;
	std::vector<ParameterBase*> staticParameters_;

	double ti_;
	double tj_;

	bool initialized_ = false;

	std::vector<int> stateiParametersActive_; //This is used to communicate back to the state which parameters are constrained by this measurement.
	std::vector<int> statejParametersActive_; //This is used to communicate back to the state which parameters are constrained by this measurement.

	std::string name_ = "";
};


#endif /* INCLUDE_CONFUSION_MEASUREMENTBASE_H_ */
