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

#ifndef INCLUDE_CONFUSION_PARAMETERBASE_H_
#define INCLUDE_CONFUSION_PARAMETERBASE_H_

#include <vector>
#include <string>
#include <Eigen/Core>
#include <ceres/ceres.h>
#include "confusion/LocalParameterization.h"


//This does not take ownership of the parameter data
class ParameterBase {
public:
	/**
	 * Create a new Parameter. Parameters are set with constant_ = false by default.
	 * @param data Pointer to the start of the array of parameter data. The ParameterBase does NOT take ownership of the data.
	 * @param size Global size of the parameter
	 * @param name Name of the parameter (just used for diagnostics and in the Diagram class)
	 * @param constant If true, the parameter value will not be optimized
	 * @param parameterization Pointer to an associated local parameterization. Set to nullptr when no local parameterization is used.
	 */
	ParameterBase(double* data, size_t size, std::string name, bool constant = false,
			std::shared_ptr<LocalParameterizationBase> parameterization = nullptr):
				data_(data), size_(size), name_(name), constant_(constant),
				parameterization_(parameterization) {
		if (parameterization_)
			localSize_ = parameterization_->LocalSize();
		else
			localSize_ = size_;
	}

	/**
	 * Create a new Parameter. With this constructor, constant_ = false by default.
	 * @param data Pointer to the start of the array of parameter data. The ParameterBase does NOT take ownership of the data.
	 * @param size Global size of the parameter
	 * @param name Name of the parameter (just used for diagnostics and in the Diagram class)
	 * @param parameterization Pointer to an associated local parameterization. Set to nullptr when no local parameterization is used.
	 */
	ParameterBase(double* data, size_t size, std::string name,
			std::shared_ptr<LocalParameterizationBase> parameterization):
				data_(data), size_(size), name_(name), constant_(false),
				parameterization_(parameterization) {
		if (parameterization_)
			localSize_ = parameterization_->LocalSize();
		else
			localSize_ = size_;
	}

	//This tells the ConFusor to add the parameter to the prior constraint once it becomes active
	void setInitialConstraintWeighting(const Eigen::MatrixXd& w) {
		if (w.rows() != localSize_ || w.cols() != localSize_) {
			//todo Throw an exception
			std::cout << "ERROR: Trying to set an initial constraint weighting with the wrong size!" << std::endl;
			return;
		}
		if (active_) {
			std::cout << "ERROR: Trying to set an initial constraint weighting for a parameter that is already active! "
					"This should be done before starting fusion" << std::endl;
			return;
		}
		initialConstraintWeighting_ = w;
		immediatelyAddToPrior_ = true;
	}

	//todo Use the active flag instead of HasParameterBlock. Need to set the parameter active even if it is constant, though.
	void addToProblem(ceres::Problem* problem) const {
		if (constant_) {
			//todo Remove this check once I am sure that its not needed
			if (problem->HasParameterBlock(data_))
				problem->SetParameterBlockConstant(data_);
			else
				std::cout << "Trying to set a parameter const that isn't in the ceres problem???" << std::endl;
		}
		else if (parameterization_) {
//			std::cout << "Setting local parameterization for variable of size " << size_ << std::endl;
			problem->SetParameterization(data_, parameterization_.get());
		}
	}

	//Clone the parameter, copying the data into the desired location, but preserving the internal state of the parameter
	//This is used for passing that state of parameters within the state over time
	ParameterBase clone(double* data) const {
		ParameterBase param(data, size_, name_, constant_, parameterization_);

		//Copy over the values of the parameter
		for (int i=0; i<size_; ++i)
			data[i] = data_[i];

		//Copy over the internal state
		param.immediatelyAddToPrior_ = immediatelyAddToPrior_;
		param.initialConstraintWeighting_ = initialConstraintWeighting_;

		return param;
	}

	void toCout() const {
		std::cout << "[";
		for(int i=0; i<size_; ++i) {
			std::cout << data_[i];
			if (i+1 < size_)
				std::cout << ",";
		}
		std::cout << "]";
	}

	void setConstant() {
		if (priorConstraintActive_) {
			std::cout << "ERROR: Cannot directly set parameter " << name_ <<
					" constant because it is active in the prior constraint!" << std::endl;
			return;
		}
		constant_ = true;
	}
	void unsetConstant() { constant_ = true; }

//protected:

	double* data_;
	size_t size_; //The size of the parameter before applying the local parameterization (e.g. 4 for a quaternion)
	size_t localSize_;
	std::shared_ptr<LocalParameterizationBase> parameterization_; //Would be nice not to have this here to avoid the ceres dependency. Also, does ceres have to take ownership of the parameterization?
	bool constant_ = false;
	bool active_ = false;

	bool immediatelyAddToPrior_ = false; ///< When true, a prior distribution on this parameter is specified, and the parameter will be immediately added to the prior constraint when it first goes active
	Eigen::MatrixXd initialConstraintWeighting_; //When a parameter should have some prior constraint when starting fusion, this weighting will be applied for it in the prior constraint when it is first active for a connected marginalized state.
	bool priorConstraintActive_ = false;
	int priorConstraintLocalPosition_; //Indicates where the parameter sits among the static parameters (NOT including the state parameters!) in the prior constraint.

	std::string name_ = "";
};

//This class copies and fixes the values of a parameter for use in marginalization
class FixedParameter {
public:
	FixedParameter(ParameterBase paramIn) {
		copyOfData_.resize(paramIn.size_);
		for (int i=0; i<paramIn.size_; ++i)
			copyOfData_(i) = paramIn.data_[i];
		size_ = paramIn.size_;
		localSize_ = paramIn.localSize_;
		parameterization_ = paramIn.parameterization_;
		constant_ = paramIn.constant_;
		name_ = paramIn.name_;
//std::cout << "parameter fixed at " << copyOfData_.transpose() << std::endl;
	}

	Eigen::VectorXd copyOfData_;
//	double* data_;
	size_t size_; //The size of the parameter before applying the local parameterization (e.g. 4 for a quaternion)
	size_t localSize_;
	std::shared_ptr<LocalParameterizationBase> parameterization_; //Would be nice not to have this here to avoid the ceres dependency. Also, does ceres have to take ownership of the parameterization?
	bool constant_;
	std::string name_;
};


#endif /* INCLUDE_CONFUSION_PARAMETERBASE_H_ */
