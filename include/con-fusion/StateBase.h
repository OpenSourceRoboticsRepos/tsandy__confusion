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

#ifndef INCLUDE_CONFUSION_STATEBASE_H_
#define INCLUDE_CONFUSION_STATEBASE_H_

#include <memory>
#include <deque>
#include <vector>
#include <Eigen/Core>
#include "con-fusion/MeasurementBase.h"
#include "con-fusion/ParameterBase.h"
#include "con-fusion/PriorConstraint.h"
#include "con-fusion/StaticParameterVector.h"

/**
 * @brief The base class for the estimated state.
 *
 */
class StateBase {
public:
	StateBase(double t, int numProcessSensors, int numUpdateSensors):
		t_(t), numProcessSensors_(numProcessSensors), numUpdateSensors_(numUpdateSensors),
		updateMeasurements_(numUpdateSensors), processChains_(numProcessSensors) { }

	virtual ~StateBase() { }

	/**
	 * \brief Set the confidence in the initial values of the first state parameters.
	 *
	 * Set the prior confidence in the initial values of the first state parameters.
	 * These weightings, which are the inverse standard deviation of the paremeters,
	 * define the initial ConFusor::priorConstraint_ once each state parameter
	 * becomes active. If no initial state weighting is set, there will be no
	 * prior constraint on the first state and the parameters will only be
	 * constrained by the linked measurements. It can be useful to constrain
	 * some of the state parameters which are not immediately observable from the
	 * first measurements (e.g. IMU biases).
	 *
	 * @param stateParamWeightings A vector of square matrices which represent
	 * the confidence in the initial values of the state parameters. The length
	 * of the vector should match the number of StateBase::parameters_. Each matrix
	 * should have size matching the local size of the parameter at the same index.
	 * To only set an initial constraint for some parameters, pass a matrix of size
	 * 0x0 for the parameters which should not have an initial constraint.
	 */
	void setInitialStateWeighting(std::vector<Eigen::MatrixXd> stateParamWeightings) {
		if (stateParamWeightings.size() != parameters_.size()) {
			std::cout << "ERROR: setInitialStateConfidence called with the wrong number of weighting matrices. "
					"If a state parameter has no prior constraint, send an empty matrix for it." << std::endl;
		}

		for (int i=0; i<stateParamWeightings.size(); ++i) {
			if (stateParamWeightings[i].rows() > 0)
				parameters_[i].setInitialConstraintWeighting(stateParamWeightings[i]);
		}
	}

	/**
	 * @brief Assign a new update measurement to the state
	 *
	 * Assign a new update measurement to the state. This is called by the MeasurementManager.
	 *
	 * @param measPtr Pointer to the measurement being added.
	 * @param staticParameters The static parametes being optimized.
	 * 		These are passed so that new static parameters can be added from the
	 * 		new update measurement (e.g. if a new feature is observed in the latest image).
	 * @return Return true if the measurement was accepted and added to the state, false otherwise.
	 */
	bool addUpdateMeas(std::shared_ptr<UpdateMeasBase> measPtr,
			StaticParameterVector& staticParameters) {
		if (addUpdateMeasDerived(measPtr, staticParameters)) {
			measPtr->assignParameters(&parameters_, staticParameters);
		}
		else
			return false;

		return true;
	}


	virtual bool addUpdateMeasDerived(std::shared_ptr<UpdateMeasBase> measPtr,
			StaticParameterVector& staticParameters) {
//std::cout << "Adding update meas at " << measPtr->t_ << " to state at " << t_ << std::endl;

		//This check is in the default derived implementation so that the user
		//can optionally pass measurements beyond the specified number of sensors
		if (measPtr->measType_ < updateMeasurements_.size())
			updateMeasurements_[measPtr->measType_].push_back(measPtr);
		else {
			std::cout << "WARNING: State tried adding an update measurement with undefined type! Dropping the measurement." << std::endl;
			return false;
		}

		return true;
	}

	//todo Unify this with addUpdateMeasurement?
	virtual void addProcessMeas(std::shared_ptr<ProcessMeasBase> measPtr) {
		if (measPtr->measType_ < processChains_.size())
			processChains_[measPtr->measType_]->measurements_.push_back(measPtr);
		else
			std::cout << "WARNING: State tried adding a process measurement with undefined type! Dropping the measurement." << std::endl;
//std::cout << "Added process meas at " << measPtr->t_ << " to state at " << t_ << ". There are now " << processChains_[measPtr->measType_]->measurements_.size() << " measurements_." << std::endl;
	}

	//Used to initialize the first state before starting senor fusion. The passed
	//update and process measurements can be used to set the state parameters and
	//time, but the measurements vectors cannot be modified. The appropriate
	//measurments will be assigned to the initialized state when setting up the
	//first optimization problem. If the measurements required to initialize the
	//first state have not yet been received, return false.
	virtual bool initFirstState(
			const std::vector<std::deque<std::shared_ptr<ProcessMeasBase>>>& processMeasBuffer,
			const std::vector<std::deque<std::shared_ptr<UpdateMeasBase>>>& updateMeasBuffer,
			StaticParameterVector& staticParameters) = 0;

	//Used to create a new state from the most recent one during sensor fusion.
	//The parameter values from this state can be copied over to the new one if
	//desired and the process and update measurements can be used to initialize
	//the values as well. If the measurements required to initialize the
	//new state have not yet been received, return a null pointer.
	virtual std::shared_ptr<StateBase> createNextState(
			const std::vector<std::deque<std::shared_ptr<ProcessMeasBase>>>& processMeasBuffer,
			const std::vector<std::deque<std::shared_ptr<UpdateMeasBase>>>& updateMeasBuffer,
			StaticParameterVector& staticParameters) = 0;

	virtual void print() { }

	size_t residualDimension() {
		size_t errorDim = 0;
		for (int i=0; i<numUpdateSensors_; ++i)
			for (int j=0; j<updateMeasurements_[i].size();  ++j)
				errorDim += updateMeasurements_[i][j]->residualDimension();
		for (int i=0; i<numProcessSensors_; ++i)
			errorDim += processChains_[i]->residualDimension();
		return errorDim;
	}

	//Check if any of the passed parameters are not yet in the prior problem before
	//marginalizing out this state. If one is not, add it.
	void addNewParametersToPrior(StaticParameterVector& staticParameters, PriorConstraint& priorConstraint) {
		for (int i=0; i<numUpdateSensors_; ++i) {
			for (int j=0; j<updateMeasurements_[i].size(); ++j) {
				for (int k=0; k<updateMeasurements_[i][j]->staticParameterPointers_.size(); ++k) {
					staticParameters.addParameterToPrior(updateMeasurements_[i][j]->staticParameterPointers_[k], priorConstraint);
				}
			}
		}
		for (int i=0; i<numProcessSensors_; ++i) {
			for (int j=0; j<processChains_[i]->staticParameterPointers_.size(); ++j) {
				staticParameters.addParameterToPrior(processChains_[i]->staticParameterPointers_[j], priorConstraint);
			}
		}
	}

	//A one-time check to make sure that the user has implemented the dervied state properly
	void check() {
		if (parameters_.empty())
			std::cout << "ERROR: State parameters_ is empty! You must specify the state parameters in the derived class!" << std::endl;
		if (processChains_.size() != numProcessSensors_) {
			std::cout << "ERROR: The processChains_ vector is not properly setup!" << std::endl;
		}
		for (const auto& processChain: processChains_) {
			if (!processChain)
				std::cout << "ERROR: One process chain is NULL in processChains_!" << std::endl;
		}
	}

	//Reset the state. This is used when tracking is stopped and restarted.
	void reset() {
		//Clear out the update measurements
		for (int i=0; i<numUpdateSensors_; ++i)
			updateMeasurements_[i].clear();
		//Reset the process chains
		for (int i=0; i<numProcessSensors_; ++i)
			processChains_[i]->reset();
		residualBlockIds_.clear();
	}

//private:
	double t_;

	const size_t numProcessSensors_; ///< The number of process measurement sensors/models in the sensor fusion problem.
	const size_t numUpdateSensors_; ///< The number of update measurement sensors/models in the sensor fusion problem.

	//todo Set these automatically somewhere?
	size_t stateGlobalSize_; ///< The dimension of the parameters the make up the state.
	size_t stateLocalSize_; ///< The dimension of the parameters the make up the
							///< state in local space (will be smaller than
							///< StateBase::stateGlobalSize_ when a ParameterBase::parameterization_ is used).

	std::vector<std::deque<std::shared_ptr<UpdateMeasBase>>> updateMeasurements_; ///< Holds all of the update measurments linked to the state.
	std::vector<std::shared_ptr<ProcessChain>> processChains_; ///< Holds all of the process chains starting from this state.

	std::vector<ParameterBase> parameters_; ///< Holds all of the parameter blocks in the state.

	std::vector<ceres::ResidualBlockId> residualBlockIds_; ///< Keeps track of which residual blocks are linked to this state in the Ceres solver. This is needed to get all of the relevent residual blocks when marginalizing the state.

};


#endif /* INCLUDE_CONFUSION_STATEBASE_H_ */
