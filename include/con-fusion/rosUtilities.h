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

#ifndef INCLUDE_CON_FUSION_ROSUTILITIES_H_
#define INCLUDE_CON_FUSION_ROSUTILITIES_H_

#include <vector>
#include <Eigen/Core>
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <std_msgs/Float64MultiArray.h>
#include "con-fusion/StateVector.h"
#include "con-fusion/StaticParameterVector.h"

//Iteration callback to tell ceres to stop solving the current problem because
//either the node was terminated with ctrl-c or the boolean flag passed requests it
//todo Remove the ros::ok check and move this somewhere else?
class SolverOverrunCallback: public ceres::IterationCallback {
public:
	SolverOverrunCallback(const bool& abortSolver, const int minIterations = 0)
				: abortSolver_(abortSolver), minIterations_(minIterations) { }

    virtual ceres::CallbackReturnType operator()(const ceres::IterationSummary& summary) {
    	//Allow the user to terminate the optimization if desired
    	if (!ros::ok())
    		return ceres::SOLVER_ABORT;
    	else if (abortSolver_ && summary.iteration >= minIterations_) {
			std::cout << "\n--------Solver stopping early because the next image is ready---------\n" << std::endl;
			return ceres::SOLVER_TERMINATE_SUCCESSFULLY;
    	}

    	return ceres::SOLVER_CONTINUE;
    }

    const bool& abortSolver_;
    const int minIterations_;
};

std_msgs::Float64MultiArray getBatchMessage(StateVector stateVector, std::string label) {
	int num_states = stateVector.size();
	int dataDim = stateVector.front()->stateGlobalSize_ + 1;

	std_msgs::Float64MultiArray msg;
	msg.layout.dim.resize(2);
	msg.layout.dim[0].label = label; //Used to label the plots in matlab
	msg.layout.dim[0].size = num_states;
	msg.layout.dim[0].stride = num_states*dataDim;
	msg.layout.dim[1].label = "state";
	msg.layout.dim[1].size = dataDim;
	msg.layout.dim[1].stride = dataDim;
	msg.data.resize(num_states*dataDim);

	for (int i=0; i<num_states; ++i) {
		msg.data[dataDim*i] = stateVector[i]->t_;
		int index = 1;
		for (const auto& param: stateVector[i]->parameters_) {
			for (int k=0; k<param.size_; ++k) {
				msg.data[dataDim*i+index] = param.data_[k];
				++index;
			}
		}

		if (dataDim != index)
			std::cerr << "ERROR: index mismatch inside of getBatchMessage! dataDim=" << dataDim << "; index=" << index << std::endl;
	}

	return msg;
}

void writeBatchToBag(StateVector stateVector, std::string label, rosbag::Bag& bag_out) {
	std_msgs::Float64MultiArray msg = getBatchMessage(stateVector, label);
	bag_out.write("/batch", ros::Time::now(), msg);
//	std::cout << "Wrote a batch of " << stateVector.size() << " states to the bag file." << std::endl;
}

std_msgs::Float64MultiArray getStaticParamMessage(
		StaticParameterVector staticParameterVector, double t) {
	int dataDim = staticParameterVector.globalSize() + 1;

	std_msgs::Float64MultiArray msg;
	msg.layout.dim.resize(1);
	msg.layout.dim[0].label = "staticParameters";
	msg.layout.dim[0].size = dataDim;
	msg.layout.dim[0].stride = dataDim;
	msg.data.resize(dataDim);

	msg.data[0] = t;
	int index = 1;
	for (auto& iter: staticParameterVector) {
		for (int k=0; k<iter.second.size_; ++k) {
			msg.data[index] = iter.second.data_[k];
			++index;
		}
	}

	if (dataDim != index)
		std::cerr << "ERROR: index mismatch inside of publishStaticParams!" <<
				" dataDim=" << dataDim << "; index=" << index << std::endl;

	return msg;
}

void writeStaticParamsToBag(StaticParameterVector staticParameterVector,
		double t, rosbag::Bag& bag_out) {
	std_msgs::Float64MultiArray msg  = getStaticParamMessage(staticParameterVector, t);
	bag_out.write("/staticParameters", ros::Time::now(), msg);

//	std::cout << "Wrote " << staticParameterVector.globalSize() + 1 <<
//			" staticParameter values to the bag file." << std::endl;
}

void getResidualsMessages(
		const Eigen::VectorXd& priorResidual,
		const std::vector<Eigen::VectorXd>& processResiduals,
		const std::vector<Eigen::VectorXd>& updateResiduals,
		std_msgs::Float64MultiArray& priorMsg,
		std_msgs::Float64MultiArray& processMsg,
		std_msgs::Float64MultiArray& updateMsg) {

	int priorDim = priorResidual.size();
	priorMsg.layout.dim.resize(1);
	priorMsg.layout.dim[0].label = "priorResidual";
	priorMsg.layout.dim[0].size = priorDim;
	priorMsg.layout.dim[0].stride = priorDim;
	priorMsg.data.resize(priorDim);
	for (int i=0; i<priorResidual.size(); ++i) {
		priorMsg.data[i] = priorResidual(i);
	}

	if (!processResiduals.empty()) {
		//Get the size of the biggest residual
		int processDim = 0;
		for (int i=0; i<processResiduals.size(); ++i) {
			if (processResiduals[i].size() > processDim)
				processDim = processResiduals[i].size();
		}
		processMsg.layout.dim.resize(2);
		processMsg.layout.dim[0].label = "processResidual";
		processMsg.layout.dim[0].size = processResiduals.size();
		processMsg.layout.dim[0].stride = processResiduals.size()*processDim;
		processMsg.layout.dim[1].label = "processResidual";
		processMsg.layout.dim[1].size = processDim;
		processMsg.layout.dim[1].stride = processDim;
		processMsg.data.resize(processResiduals.size()*processDim);
		for (int i=0; i<processResiduals.size(); ++i) {
			for (int j=0; j<processResiduals[i].size(); ++j) {
				processMsg.data[i*processDim + j] = processResiduals[i](j);
			}
			//Fill in zeros for the unused elements
			for (int j=processResiduals[i].size(); j<processDim; ++j)
				processMsg.data[i*processDim + j] = 0.0;
		}
	}

	if (!updateResiduals.empty()) {
		//Get the size of the biggest residual
		int updateDim = 0;
		for (int i=0; i<updateResiduals.size(); ++i) {
			if (updateResiduals[i].size() > updateDim)
				updateDim = updateResiduals[i].size();
		}
		updateMsg.layout.dim.resize(2);
		updateMsg.layout.dim[0].label = "updateResidual";
		updateMsg.layout.dim[0].size = updateResiduals.size();
		updateMsg.layout.dim[0].stride = updateResiduals.size()*updateDim;
		updateMsg.layout.dim[1].label = "updateResidual";
		updateMsg.layout.dim[1].size = updateDim;
		updateMsg.layout.dim[1].stride = updateDim;
		updateMsg.data.resize(updateResiduals.size()*updateDim);
		for (int i=0; i<updateResiduals.size(); ++i) {
			for (int j=0; j<updateResiduals[i].size(); ++j) {
				updateMsg.data[i*updateDim + j] = updateResiduals[i](j);
			}
			//Fill in zeros for the unused elements
			for (int j=updateResiduals[i].size(); j<updateDim; ++j)
				updateMsg.data[i*updateDim + j] = 0.0;
		}
	}
}

void writeResidualsToBag(const Eigen::VectorXd& priorResidual,
		const std::vector<Eigen::VectorXd>& processResiduals,
		const std::vector<Eigen::VectorXd>& updateResiduals,
		rosbag::Bag& bag_out) {
	std_msgs::Float64MultiArray priorMsg;
	std_msgs::Float64MultiArray processMsg;
	std_msgs::Float64MultiArray updateMsg;

	getResidualsMessages(priorResidual, processResiduals, updateResiduals,
		priorMsg, processMsg, updateMsg);

	bag_out.write("/priorResidual", ros::Time::now(), priorMsg);

	if (processMsg.layout.dim.size() > 0)
		bag_out.write("/processResiduals", ros::Time::now(), processMsg);

	if (updateMsg.layout.dim.size() > 0)
		bag_out.write("/updateResiduals", ros::Time::now(), updateMsg);

//	std::cout << "Wrote " << processResiduals.size() << " process and " << updateResiduals.size() <<
//			" update residuals to the bag file." << std::endl;
}

#endif /* INCLUDE_CON_FUSION_ROSUTILITIES_H_ */
