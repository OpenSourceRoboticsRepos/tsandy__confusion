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
#include "confusion/ParameterBase.h"
#include "confusion/StaticParameterVector.h"

/**
 * Base class for process measurements. This is typically just a bin for the
 * measurement data and references to any relevant calibration data, with the
 * sensor model / cost function implemented in the corresponding ProcessChain.
 */
class ProcessMeasBase {
public:
	/**
	 * Base class constructor
	 *
	 * @param measType The integer identifier for the measurement type.
	 * @param t The timestamp for the measurement
	 */
	ProcessMeasBase(int measType, double t): measType_(measType), t_(t) { }
	virtual ~ProcessMeasBase() { }

	int measType_; ///< Measurement index identifier
	double t_; ///< Timestamp
};

/**
 * The base class for update measurements (i.e. measurements which provide information
 * about the value of the parameters of a single state instance)
 */
class UpdateMeasBase {
public:
	/**
	 * Base class constructor
	 *
	 * @param measType The integer identifier for the measurement type.
	 * @param t The timestamp for the measurement
	 */
	UpdateMeasBase(int measType, double t): measType_(measType), t_(t) { }
	virtual ~UpdateMeasBase() { }

	/**
	 * @brief Assign the state and static parameters to the measurement.
	 *
	 * This is
	 * called by MeasurementManager when the update measurement is assigned to its
	 * state.
	 *
	 * @param stateParameters The parameter vector of the state to which the measurement is being assigned
	 * @param staticParameterVector The static parameter vector for the overall sensor fusion problem
	 */
//	void assignParameters(std::vector<ParameterBase>* stateParameters,
//			StaticParameterVector& staticParameterVector) {
//		stateParameters_ = stateParameters;
//
//		//Activate the state parameters linked to this measurement
//		for (int p=0; p<stateParametersActive_.size(); ++p)
//			(*stateParameters_)[stateParametersActive_[p]].active_ = true;
//
//		//Link the static parameter data pointers to their ParameterBase objects
//		for (int i=0; i<staticParameterPointers_.size(); ++i) {
//			ParameterBase* param = staticParameterVector.getParameter(staticParameterPointers_[i]);
//			if (param)
//				staticParameters_.push_back(param);
//			else
//				std::cout << "ERROR: UpdateMeas couldn't find the static parameter at data pointer index " << i << std::endl;
//		}
////std::cout << "Update measurement type " << measType_ << " at " << t_ << " linked to " << staticParameterPointers_.size() << " static parameters" << std::endl;
//
//		initialize();
//	}

	/**
	 * Called to initialize the measurement so that it will be used in the ConFusor.
	 */
	virtual void initialize() {
		initialized_ = true;
	}

	/**
	 * @brief Add the associated cost function to the optimization problem. This
	 * will be called every time the MHE problem is built and solved.
	 *
	 * @param problem A pointer to the underlying Ceres problem
	 * @return The residual id of the associated residual function. This is then used by the ConFusor during state marginalization.
	 */
	virtual ceres::ResidualBlockId addCostToProblemDerived(ceres::Problem* problem,
			std::vector<ParameterBase>* stateParameters,
			std::vector<int>& activeStateParameterIndices,
			std::vector<double*>& staticParameterAddresses) = 0;

	//todo Make the first two arguments const?
	ceres::ResidualBlockId addCostToProblem(ceres::Problem* problem,
			std::vector<ParameterBase>* stateParameters,
			StaticParameterVector& staticParameterVector) {
		std::vector<int> activeStateParameterIndices;
		std::vector<double*> staticParameterAddresses;
		ceres::ResidualBlockId id = addCostToProblemDerived(problem, stateParameters,
				activeStateParameterIndices, staticParameterAddresses);

		//Activate the state parameters linked to this measurement and link them to the measurement
		stateParameters_.clear();
		for (int p=0; p<activeStateParameterIndices.size(); ++p) {
			(*stateParameters)[activeStateParameterIndices[p]].active_ = true;
			stateParameters_.push_back(&(*stateParameters)[activeStateParameterIndices[p]]);
		}

		//Link the static parameter data pointers to their ParameterBase objects
		staticParameters_.clear();
		for (int i=0; i<staticParameterAddresses.size(); ++i) {
			ParameterBase* param = staticParameterVector.getParameter(staticParameterAddresses[i]);
			if (param)
				staticParameters_.push_back(param);
			else
				std::cout << "ERROR: UpdateMeas couldn't find the static parameter at data pointer index " << i << std::endl;
		}
//std::cout << "Update measurement type " << measType_ << " at " << t_ << " linked to " << staticParameterPointers_.size() << " static parameters" << std::endl;

		initialize();

		return id;
	}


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

//		if (initialized_) {
//			if (!stateParameters_) {
//				std::cout << "ERROR: Update measurement at t=" << t_ <<
//					" does not have any state parameters assigned to it!" << std::endl;
//				res = false;
//			}
//		}

		if (!checkDerived())
			res = false;

		return res;
	}

	/**
	 * User defined additional sanity checks
	 */
	virtual bool checkDerived() { return true; }

	int measType_; ///< Measurement index identifier
	double t_; ///< Timestamp
	bool initialized_ = false; ///< Indicates if the measurement should be used for optimization. If this is false, it won't be used in the ConFusor.
							   ///< This can be set by false by the user to ignore certain measurements when desired.

	std::vector<ParameterBase*> stateParameters_; ///< Pointer to the state parameter vector for the associated state

//	std::vector<double*> staticParameterPointers_; ///< Vector of addresses for the associated static parameters.
												   ///< This should be populated by the user-defined functions.
	std::vector<ParameterBase*> staticParameters_; ///< Vector of pointers to the linked StaticParameters.
												   ///< This is populated internally by ConFusion using the staticParameterPointers_.

//	std::vector<int> stateParametersActive_; ///< This is used to communicate back to the state which parameters are constrained by this measurement.

	std::string name_ = ""; ///< Name assigned to the measurement type. This is only used for printing and for the automatically generated MHE diagrams
};

//Process meas cost functions are always built from a chain of process measurements linking two states
/**
 * The base class for a chain of process measurements linking two states.
 */
class ProcessChain {
public:
	/**
	 * The constructor is empty so that the ProcessChains can be created within
	 * the StateBase constructor before any measurements have been received and
	 * before the sensor fusion problem has been set up.
	 */
	ProcessChain() { }
	virtual ~ProcessChain() { }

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
	}

	/**
	 * @brief Initialize the process chain, activating it in the sensor fusion problem
	 *
	 * A derived implementation can be created to set up the links to optimized parameters
	 * and set up the cost function.
	 */
	virtual void initialize() {
		initialized_ = true;
	}

	/**
	 * Add the corresponding cost function to the underlying optimization problem.
	 * This is called once every time the MHE problem is built and solved.
	 *
	 * @param problem Pointer to the underlying Ceres optimization problem, to which the cost function should be added
	 * @param residualId The Ceres-assigned id of the residual function should be returned here.
	 */
	virtual bool addCostToProblem(ceres::Problem* problem, ceres::ResidualBlockId& residualId) = 0;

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
	 * This should reset any internal memory in the derived ProcessChain when reset() is called.
	 */
	virtual void derivedReset() { };



	std::deque<std::shared_ptr<ProcessMeasBase>> measurements_; ///< The process measurements that make up the process chain

	std::vector<ParameterBase>* xi_parameters_ = nullptr; ///< A pointer to the vector of state parameters at the front end of the process chain
	std::vector<ParameterBase>* xj_parameters_ = nullptr; ///< A pointer to the vector of state parameters at the back end of the process chain

	std::vector<double*> staticParameterPointers_; ///< A vector of pointers to the raw data of the static parameters linked to the ProcessChain.
												   ///< This should be populated by the derived implementation.
	std::vector<ParameterBase*> staticParameters_; ///< Vector of pointers to the linked StaticParameters.
												   ///< This is populated internally by ConFusion using the staticParameterPointers_.


	double ti_; ///< The timestamp of the state at the front end of the process chain.
	double tj_; ///< The timestamp of the state at the back end of the process chain.

	bool initialized_ = false; ///< Indicates if the measurement should be used for optimization. If this is false, it won't be used in the ConFusor.
							   ///< This can be set by false by the user to ignore certain measurements when desired.

	std::vector<int> stateiParametersActive_; ///< Vector of indices of the state parameter vector where linked parameters are located. This is used to communicate back to the state which parameters are constrained by this measurement.
											  ///< This should be set in the derived implementation.
	std::vector<int> statejParametersActive_; ///< Vector of indices of the state parameter vector where linked parameters are located. This is used to communicate back to the state which parameters are constrained by this measurement.
											  ///< This should be set in the derived implementation.

	std::string name_ = "";
};


#endif /* INCLUDE_CONFUSION_MEASUREMENTBASE_H_ */
