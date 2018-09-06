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

#ifndef INCLUDE_CONFUSION_MODELS_RANDOMWALKPROCESS_H_
#define INCLUDE_CONFUSION_MODELS_RANDOMWALKPROCESS_H_

#include <vector>
#include <memory>
#include "confusion/ProcessChain.h"

namespace confusion {


class RandomWalkProcess;

class RandomWalkProcessCost {
public:
	RandomWalkProcessCost(RandomWalkProcess* randomWalkProcess):
		randomWalkProcess_(randomWalkProcess) { }

	template <typename T>
	bool operator()(T const* const* parameters, T* residual) const;

	RandomWalkProcess* randomWalkProcess_;
};


class RandomWalkProcess : public confusion::ProcessChain {
public:
	//todo Using dynamic parameter allocation for now because need to use a dynamic cost function type. Need to remove that limitation in confusion.
	RandomWalkProcess(std::vector<double*> parameterAddresses):
			confusion::ProcessChain("RWP",true),
			parameterAddresses_(parameterAddresses) {
//		for (auto& param: parameterAddresses_)
//			residualDimension_ += param.localSize();
	}

	~RandomWalkProcess() {}

	bool createCostFunction(std::vector<confusion::Parameter>& stateParameters,
			confusion::StaticParameterVector& staticParameterVector,
			std::unique_ptr<ceres::CostFunction>& costFunctionPtr,
			std::unique_ptr<ceres::LossFunction>& lossFunctionPtr,
			std::vector<double*>& parameterDataVector,
			std::vector<confusion::Parameter*>& linkedStateParameters,
			std::vector<confusion::Parameter*>& linkedStaticParameters) {
		std::unique_ptr<ceres::DynamicAutoDiffCostFunction<RandomWalkProcessCost, 10>> constFunctionPtr_(
				new ceres::DynamicAutoDiffCostFunction<RandomWalkProcessCost, 10>(
						new RandomWalkProcessCost(this)));
		constFunctionPtr_->SetNumResiduals(residualDimension_);

		//todo Make an easy way to search for the matching
		linkedStateParameters.push_back(&stateParameters[0]);
		linkedStateParameters.push_back(&stateParameters[1]);
		parameterDataVector.push_back(stateParameters[0].data_);
		parameterDataVector.push_back(stateParameters[1].data_);
		constFunctionPtr_->AddParameterBlock(3);
		constFunctionPtr_->AddParameterBlock(4);

		residualDimension_ = 0;
		for (int i=0; i<parameterAddresses_.size(); ++i) {
			//Check if the parameter is a static parameter
			confusion::Parameter* parameterPtr = staticParameterVector.getParameter(parameterAddresses_[i]);
			if (parameterPtr) {
				linkedStaticParameters.push_back(parameterPtr);
			}
			else {
				//It is a state parameter. We need to find it.
				//todo Make an easy way to locate state parameters like is done with the StaticParametereVector?
				bool stateParameterFound = false;
				for (auto& stateParam: stateParameters) {
					if (stateParam.data_ == parameterAddresses_[i]) {
						parameterPtr = &stateParam;
						linkedStateParameters.push_back(&stateParam);
						stateParameterFound = true;
					}
				}

				if (!stateParameterFound) {
					std::cout << "ERROR: One of the parameters were not found while building the RandomWalkProcess cost function!" << std::endl;
					return false;
				}
			}

			residualDimension_ += parameterPtr->localSize();
			constFunctionPtr_->AddParameterBlock(parameterPtr->globalSize());
		}

		costFunctionPtr = std::move(constFunctionPtr_);

		lossFunctionPtr.reset();

		return true;
	}

	int residualDimension() { return residualDimension_; }


protected:
	std::vector<double*> parameterAddresses_;
	int residualDimension_ = 0;
};


template <typename T>
bool RandomWalkProcessCost::operator()(T const* const* parameters, T* residual) const {
#ifdef COST_DEBUG
	std::cout << "Starting RandomWalkProcessCost" << std::endl;
#endif


#ifdef COST_DEBUG
	std::cout << "RandomWalkProcessCost done" << std::endl;
#endif
}



} //namespace confusion



#endif /* INCLUDE_CONFUSION_MODELS_RANDOMWALKPROCESS_H_ */
