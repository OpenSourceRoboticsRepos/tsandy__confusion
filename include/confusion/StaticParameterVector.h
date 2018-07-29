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

#ifndef INCLUDE_CONFUSION_STATICPARAMETERVECTOR_H_
#define INCLUDE_CONFUSION_STATICPARAMETERVECTOR_H_

#include <map>
#include <list>
#include "confusion/ParameterBase.h"
#include "confusion/PriorConstraint.h"

class StaticParameterVector {
public:
	StaticParameterVector() { }

	//Copy constructor (used in BatchFusor)
	StaticParameterVector(const StaticParameterVector& sp):
		parameterMap_(sp.parameterMap_),
		globalSize_(sp.globalSize_) { }

	StaticParameterVector& operator=(const StaticParameterVector& spv) {
		if(this == &spv)
			return *this;

		parameterMap_ = spv.parameterMap_;
		globalSize_ = spv.globalSize_;

		return *this;
	}

	//	size_t localSize() const { return priorLocalSize_; }
	size_t numParameters() const { return parameterMap_.size(); }

	//Called from StateBase::addNewParametersToPrior when marginalizing a state
	void addParameterToPrior(double* dataPtr, PriorConstraint& priorConstraint) {
		ParameterBase* parameter = getParameter(dataPtr);
		if (parameter) {
			addParameterToPrior(*parameter, priorConstraint);
//			if (!parameter->constant_ && !parameter->priorConstraintActive_) {
//				priorConstraint.addStaticParameter(*parameter);
//				std::cout << "Added static parameter with size " <<
//						parameter->size_ << " to the prior problem" << std::endl;
//			}
//			else {
//				std::cout << "WARNING: User requested to add parameter to the prior"
//						" problem but: const=" << parameter->constant_ << " and "
//						"priorConstraintActive=" << parameter->priorConstraintActive_ << std::endl;
//			}
		}
	}
	//todo parameter can be const?
	void addParameterToPrior(ParameterBase& parameter, PriorConstraint& priorConstraint) {
			if (!parameter.constant_ && !parameter.priorConstraintActive_) {
				priorConstraint.addStaticParameter(parameter);
				std::cout << "Added static parameter with size " <<
						parameter.size_ << " to the prior problem" << std::endl;
			}
//			else {
//				std::cout << "WARNING: User requested to add parameter to the prior"
//						" problem but: const=" << parameter.constant_ << " and "
//						"priorConstraintActive=" << parameter.priorConstraintActive_ << std::endl;
//			}
	}
//	void addParameterToPrior(int parameterIndex, PriorConstraint& priorConstraint) {
////		if (parameters_[parameterIndex].constant_)
////			std::cout << "WARNING: Trying to add a constant static parameter to the prior constraint!? This shouldn't happen." << std::endl;
//		if (!parameters_[parameterIndex].constant_ && !parameters_[parameterIndex].priorConstraintActive_) {
//			priorConstraint.addStaticParameter(parameters_[parameterIndex]);
//			std::cout << "Added static parameter at index " << parameterIndex << " with size " <<
//					parameters_[parameterIndex].size_ << " to the prior problem" << std::endl;
//		}
//	}

	void addParameter(ParameterBase param) {
		parameterMap_.emplace(std::make_pair(param.data_, param));
//		parameterMap_[param.data_] = param;
		globalSize_ += param.size_;
	}

	//todo Returned address should be constant
	ParameterBase* getParameter(double* dataPtr) {
		ParameterBase* parameter;
		try {
			parameter = &(parameterMap_.at(dataPtr));
		}
		catch (const std::out_of_range& oor) {
			std::cerr << "ERROR: Didn't find parameter at " << dataPtr << " in the StaticParameterVector!" << std::endl;
			return nullptr;
		}
		return parameter;
	}

//	//Return -1 if the parameter isn't found
//	int getParameterIndex(double* dataPtr) {
//		int parameterIndex = -1;
//		try {
//			parameterIndex = parameterMap_.at(dataPtr);
//		}
//		catch (const std::out_of_range& oor) {
//			std::cerr << "ERROR: Didn't find parameter at " << dataPtr << " in the StaticParameterVector!" << std::endl;
//		}
//		return parameterIndex;
//	}

	void deactivateParameters() {
		for (auto& p: parameterMap_)
			p.second.active_ = false;
	}

	//todo Const?
	//todo How to fail gracefully?
	//Returns -1 if the parameter is not yet in the prior problem
//	int getLocalPosition(double* dataPtr) {
//		int priorPosition = -1;
//		try {
//			priorPosition = priorPositionMap_.at(dataPtr);
//		}
//		catch (const std::out_of_range& oor) {
////			std::cerr << "ERROR: Didn't find the element at " << dataPtr << " in the prior parameter map!" << std::endl;
//		}
//		return priorPosition;
//	}

//	//Called by ConFusor to add the prior parameters to the prior problem
//	//This needs to add the prior parameters in the correct order!
//	void getPriorParameterBlocks(std::vector<double*>& parameterBlocks) {
//		for (const auto &index : priorParameterIndices_)
//			parameterBlocks.push_back(parameters_[index].data_);
//	}

//	void removeParameter() { } todo
//	void makeParameterConstant() { } todo?

	//todo Add tests?
	bool check() {
		return true;
	}

	const size_t globalSize() const { return globalSize_; }

	//Don't expose standard methods to remove or modify elements
//	ParameterBase& operator[](size_t pos) { return parameters_[pos]; }
//	const ParameterBase& operator[](size_t pos) const { return parameters_[pos]; }
//	ParameterBase& front() { return parameterMap_.front(); }
//	ParameterBase& back() { return parameters_.back(); }
	std::map<double*, ParameterBase>::iterator begin() { return parameterMap_.begin(); }
	std::map<double*, ParameterBase>::iterator end() { return parameterMap_.end(); }
	std::map<double*, ParameterBase>::const_iterator begin() const { return parameterMap_.begin(); }
	std::map<double*, ParameterBase>::const_iterator end() const { return parameterMap_.end(); }
	std::size_t size() const { return parameterMap_.size(); }

private:
	std::map<double*, ParameterBase> parameterMap_;
	size_t globalSize_ = 0;
};


#endif /* INCLUDE_CONFUSION_STATICPARAMETERVECTOR_H_ */
