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

#ifndef INCLUDE_CONFUSION_CONFUSOR_H_
#define INCLUDE_CONFUSION_CONFUSOR_H_

//#define OPT_DEBUG
//#define DEBUG_PRIOR
//#define PRINT_PRIOR_COST

#include <ceres/ceres.h>
#include <ros/ros.h>
#include "confusion/StateVector.h"
#include "confusion/MeasurementManager.h"
#include "confusion/ProcessChain.h"
#include "confusion/UpdateMeasurement.h"
#include "confusion/Parameter.h"
#include "confusion/StateBase.h"
#include "confusion/StaticParameterVector.h"
#include "confusion/PriorConstraint.h"
#include "confusion/utilities/utilities.h"

namespace confusion {

/**
 * @brief This class builds and solves a Moving Horizon Estimator problem for use
 * 		in online sensor fusion.
 *
 */
class ConFusor {
public:
	/**
	 * Construct a new ConFusor problem.
	 *
	 * \param firstStatePtr A pointer to an instance of the derived state is used to seed the
	 * constuction of new states in the ConFusor.
	 */
	ConFusor(std::shared_ptr<StateBase> firstStatePtr);
	~ConFusor();

	/**
	 * Add a new process measurement to the ConFusor. It will be assigned to the
	 * appropriate state the next time assignMeasurements() is called.
	 * This can be called from a different thread than the one that calls assignMeasurements.
	 *
	 * @param Shared pointer to the measurement
	 */
	void addProcessMeasurement(std::shared_ptr<ProcessMeasurement> processMeasurement);
	/**
	 * Add a new update measurement to the ConFusor. It will be assigned to the
	 * appropriate state the next time assignMeasurements() is called.
	 * This can be called from a different thread than the one that calls assignMeasurements.
	 *
	 * @param Shared pointer to the measurement
	 */
	void addUpdateMeasurement(std::shared_ptr<UpdateMeasurement> updateMeasurement);
	/**
	 * Add a new set of process measurements to the ConFusor. It will be assigned to the
	 * appropriate state the next time assignMeasurements() is called. The
	 * measurements can be of different types.
	 * This can be called from a different thread than the one that calls assignMeasurements.
	 *
	 * @param Vector of shared pointers to the measurements
	 */
	void addProcessMeasurements(std::vector<std::shared_ptr<ProcessMeasurement>> processMeasurements);
	/**
	 * Add a new set of process measurement to the ConFusor. It will be assigned to the
	 * appropriate state the next time assignMeasurements() is called. The
	 * measurements can be of different types.
	 * This can be called from a different thread than the one that calls assignMeasurements.
	 *
	 * @param Vector of shared pointers to the measurements
	 */
	void addUpdateMeasurements(std::vector<std::shared_ptr<UpdateMeasurement>> updateMeasurements);

	/**
	 * @brief Set the solver options for the MHE optimization problems
	 *
	 * @param numThreads Number of threads used for cost function computations. Regardless of this value, only one thread is used for the final optimization computations, though.
	 * @param maxIterations Maximum number of iterations allowed for the solver.
	 */
	void setSolverOptions(int numThreads, int maxIterations);

	/**
	 * @brief Create new states and assign measurements to the states
	 *
	 * This should be called by the estimation thread to first set up the problem structure
	 * such that additional logic can be used to manage the optimized states and
	 * parameters.
	 *
	 * @return Returns true if a new state was created
	 */
	bool assignMeasurements();

	/**
	 * @brief Get the covariance between two estimated parameters after solving
	 * @param param1
	 * @param param1_size
	 * @param param2
	 * @param param2_size
	 * @param ss
	 * @param cov_out
	 */
	void checkCovariance(const double* param1, const size_t param1_size,
		const double* param2, size_t param2_size, std::string ss,
		Eigen::MatrixXd* cov_out = nullptr);
	int numStates() { return stateVector_.size(); }

	//todo This should be done automatically when assigning measurements!
	void addStaticParameter(Parameter param);
//	void addStaticParameter(Parameter param, Eigen::MatrixXd initialWeighting);
	void optimize();
	void setUpProblem();
	//todo void marginalizeStaticParameters();
	void getResiduals(Eigen::VectorXd& priorResidual,
			std::vector<Eigen::VectorXd>& processResiduals,
			std::vector<Eigen::VectorXd>& updateResiduals);
//	void marginalizeState();
	void marginalizeFrontStates(int numStatesToMarginalize, StateVector* statesOut = nullptr);
	void setStaticParamsConstant(std::vector<double*> parameters);
	void removeStaticParameters(std::vector<double*> parameters);

	/**
	 * Remove a middle state from the batch by throwing out the update
	 * measurements and merging the process measurements with the previous state.
	 *
	 * \param index The index of the state to be removed
	 */
	void removeIntermediateState(int index);
	bool checkProblemSetup();
//	void resetState(); //todo To reset tracking if it has been lost
	void setIterationCallback(std::shared_ptr<ceres::IterationCallback> callback) {
		callback_ = callback;
		solverOptions_.callbacks.push_back(callback_.get());
	}
	void verbosePrint();
	void briefPrint();
//	void setSolverParameters() { }
	void stopTracking(StateVector* statesOut = nullptr);

	ceres::Problem* problem_ = nullptr;
	ceres::Problem::Options problemOptions_;
	ceres::Solver::Options solverOptions_;
	std::shared_ptr<ceres::IterationCallback> callback_;
	ceres::Solver::Summary summary_;

	//todo Make a dedicated type for the marginalized parameters?
	std::vector<FixedParameter> marginalizedParams_;
//	std::vector<double*> priorParams_; //This is sent at problem.AddResidualBlock to tell Ceres which parameters are involved

	PriorConstraint priorConstraint_;

//	PriorCost* priorCost_ = nullptr;
	ceres::ResidualBlockId priorResidualId_;
//	Eigen::VectorXd priorErrorOffset_;
//	Eigen::MatrixXd priorCostWeighting_;
	Eigen::VectorXd lastPriorError_;
	Eigen::MatrixXd Hstar_lastStateMarg_;
	Eigen::VectorXd bstar_lastStateMarg_;

	MeasurementManager measurementManager_;
	StateVector stateVector_;
	StaticParameterVector staticParameters_;

	ros::Time t_start_, t_end_;

	int numThreads_ = 4;
	int maxIterations_ = 20;

	bool firstNewTag = false;
	Eigen::MatrixXd priorJacobian;

	Eigen::MatrixXd stateInitialWeighting_; //Store this so that tracking can be stopped and restarted

private:
//	void setMarginalizedParams();
};

} // namespace confusion

#endif /* INCLUDE_CONFUSION_CONFUSOR_H_ */
