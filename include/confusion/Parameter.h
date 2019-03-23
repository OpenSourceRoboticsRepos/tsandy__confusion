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

namespace confusion {

/**
 * Class containing all of the internal status information of estimated parameters (either
 * as part of a state or static parameter).
 */
class Parameter {
  friend class FixedParameter;
	friend class PriorConstraint;
public:
	/**
	 * Create a new Parameter. Parameters are set with constant_ = false by default.
	 * @param data Pointer to the start of the array of parameter data. The Parameter does NOT take ownership of the data.
	 * @param size Global size of the parameter
	 * @param name Name of the parameter (just used for diagnostics and in the Diagram class)
	 * @param constant If true, the parameter value will not be optimized
	 * @param parameterization Pointer to an associated local parameterization. Set to nullptr when no local parameterization is used.
	 */
	Parameter(double* data, size_t size, std::string name, bool constant = false,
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
	 * @param data Pointer to the start of the array of parameter data. The Parameter does NOT take ownership of the data.
	 * @param size Global size of the parameter
	 * @param name Name of the parameter (just used for diagnostics and in the Diagram class)
	 * @param parameterization Pointer to an associated local parameterization. Set to nullptr when no local parameterization is used.
	 */
	Parameter(double* data, size_t size, std::string name,
			std::shared_ptr<LocalParameterizationBase> parameterization):
				data_(data), size_(size), name_(name), constant_(false),
				parameterization_(parameterization) {
		if (parameterization_)
			localSize_ = parameterization_->LocalSize();
		else
			localSize_ = size_;
	}

	/**
	 * When there is a prior likelihood on an estimated parameter, this function
	 * sets the confidence in the initial parameter values.
	 * @param w The stiffness matrix (inverse standard deviation) of the prior confidence in the parameter values. Should be a square matrix with size equal to the local size of the parameter.
	 */
	void setInitialConstraintWeighting(const Eigen::MatrixXd& w) {
		if (w.rows() != localSize_ || w.cols() != localSize_) {
			//todo Throw an exception
			std::cout << "ERROR: Trying to set an initial constraint weighting with the wrong size!" << std::endl;
			return;
		}
		if (active_) {
			std::cout << "ERROR: Trying to set the initial constraint weighting for parameter " << name() << " even though it is already active! "
					"This should be done before starting fusion" << std::endl;
			return;
		}
		initialConstraintWeighting_ = w;
		immediatelyAddToPrior_ = true;
	}

	/**
	 * Add the parameter to the current optimization problem being built
	 * @param problem Pointer to the ceres optimization problem
	 */
	void addToProblem(ceres::Problem* problem, bool useStaticParameterCopies = false) {
	  double *dataPtr;
	  if (useStaticParameterCopies)
	    dataPtr = secondaryValueData();
    else
      dataPtr = data_;

		if (active_ && constant_) {
			//todo Remove this check once I am sure that its not needed
			if (problem->HasParameterBlock(dataPtr))
				problem->SetParameterBlockConstant(dataPtr);
			else {
				std::cout
						<< "ERROR: Trying to set parameter " << name() << " const when it isn't in the ceres problem??? "
						<< "priorConstraintActive=" << priorConstraintActive_
						<< ", useStaticParameterCopies=" << useStaticParameterCopies
						<< ", active=" << isActive()
						<< std::endl;

				double *dataPtr2;
				if (!useStaticParameterCopies)
					dataPtr2 = secondaryValueData();
				else
					dataPtr2 = data_;
				std::cout << "Problem has the other associated parameter = " << problem->HasParameterBlock(dataPtr2) << std::endl;

				abort();
			}
		}
		else if (parameterization_) {
//			std::cout << "Setting local parameterization for variable of size " << size_ << std::endl;
			problem->SetParameterization(dataPtr, parameterization_.get());
		}
	}

	//
	/**
	 * Clone the parameter, copying the current data values into the new parameter, but
	 * maintaining the current parameter's internal state. This is used when a
	 * new state is created from the previous state during online operation.
	 * @param data The address of the new parameter data
	 * @return The cloned Parameter
	 */
	Parameter clone(double* data) const {
		Parameter param(data, size_, name_, constant_, parameterization_);

		//Copy over the values of the parameter
		for (int i=0; i<size_; ++i)
			data[i] = data_[i];

		//Copy over the internal state
		param.immediatelyAddToPrior_ = immediatelyAddToPrior_;
		param.initialConstraintWeighting_ = initialConstraintWeighting_;

		return param;
	}

	/**
	 * Convenience function to print the current data values
	 */
	void toCout() const {
		std::cout << "[";
		for(int i=0; i<size_; ++i) {
			std::cout << data_[i];
			if (i+1 < size_)
				std::cout << ",";
		}
		std::cout << "]";
	}

	/**
	 * Set the parameter constant. This should only be used before sensor fusion
	 * has started! If you want to set a parameter constant during operation
	 * use ConFusor::setStaticParamsConstant. Setting a state parameter constant
	 * during operation is not yet supported.
	 */
	void setConstant() {
		if (priorConstraintActive_) {
			//todo Note that it is not yet supported to set parameters of the
			//first state constant during operation
			std::cout << "ERROR: Cannot directly set parameter " << name_ <<
					" constant because it is active in the prior constraint! "
					"To set a parameter constant during operation, use "
					"ConFusor::setStaticParamsConstant" << std::endl;
			return;
		}
		constant_ = true;
	}
	/**
	 * Set the parameter to be optimized, starting from the creation of the next
	 * optimization problem.
	 */
	void unsetConstant() { constant_ = false; }

	void copyPrimaryValueToSecondary() {
		secondaryValue_.resize(size());
		for (int i=0; i<size_; ++i)
			secondaryValue_(i) = data_[i];
	}

	void copySecondaryValueToPrimary() {
	for (int i=0; i<size_; ++i)
		data_[i] = secondaryValue_(i);
	}

	void setValue(const Eigen::VectorXd &value) {
		if (value.rows() != size()) {
			std::cout << "ERROR: Trying to set the value of Parameter " << name()
								<< " with a data vector of the wrong size! size=" << size()
								<< ", vec size=" << value.rows() << std::endl;
			abort();
		}

		for (size_t i=0; i<size(); ++i)
			data_[i] = value(i);
	}

	const size_t size() const { return size_; }
	const size_t localSize() const { return localSize_; }
	const bool isConstant() const { return constant_; }
	const bool isActive() const { return active_; }
	const bool immediatelyAddToPrior() const { return immediatelyAddToPrior_; }
	const bool priorConstraintActive() const { return priorConstraintActive_; }
	const int priorConstraintLocalPosition() const { return priorConstraintLocalPosition_; }
	const std::string name() const { return name_; }
	const Eigen::VectorXd& secondaryValue() const { return secondaryValue_; }
	double* secondaryValueData() { return secondaryValue_.data(); }

	double* data_; ///< Address of the associated parameter data. The Parameter does not take ownership of the data.
	std::shared_ptr<LocalParameterizationBase> parameterization_; ///< Pointer to the parameter's local parameterization. Set to nullptr when no local parameterization is active.
	bool active_ = false; ///< This flag indicates if the parameter is linked to any of the cost functions in the current optimization problem.
							//todo It needs to be set by many different classes, so it is left public for now

  //todo Made theis public temporarily for testing in Smoother
	bool priorConstraintActive_ = false; ///< Indicates if this parameter is linked to the prior constraint of the current problem

protected:
	size_t size_; ///< Global size of the parameter (e.g. 4 for a quaternion)
	size_t localSize_; ///< Local size of the parameter (e.g. 3 for a quaternion)
	bool constant_ = false; ///< When true, the parameter will not be optimized
	std::string name_; ///< Name of the parameter. Just used for diagnostics.

	bool immediatelyAddToPrior_ = false; ///< When true, a prior distribution on this parameter is specified, and the parameter will be immediately added to the prior constraint when it first goes active
	Eigen::MatrixXd initialConstraintWeighting_; ///< The inverse standard deviation for the prior confidence in the parameter values
	int priorConstraintLocalPosition_; ///< Indicates where the parameter sits among the static parameters (NOT including the state parameters!) in the prior constraint.

	Eigen::VectorXd secondaryValue_; ///< A second value for this parameter that can be optmized in paralled by a second ConFusor.

};

//This class copies and fixes the values of a parameter for use in marginalization
class FixedParameter {
	friend class PriorCost;
public:
	FixedParameter(Parameter paramIn, bool useSecondaryValue = false): size_(paramIn.size_),
			localSize_(paramIn.localSize_),	parameterization_(paramIn.parameterization_),
			constant_(paramIn.constant_), name_(paramIn.name_) {
		copyOfData_.resize(paramIn.size_);
		for (int i=0; i<paramIn.size_; ++i) {
		  if (useSecondaryValue)
            copyOfData_(i) = paramIn.secondaryValue_(i);
          else
            copyOfData_(i) = paramIn.data_[i];
        }
	}

	const size_t size() const { return size_; }
	const size_t localSize() const { return localSize_; }
	const bool isConstant() const { return constant_; }
	const std::string name() const { return name_; }
	const Eigen::VectorXd data() const { return copyOfData_; }

protected:
	Eigen::VectorXd copyOfData_;
	size_t size_; //The size of the parameter before applying the local parameterization (e.g. 4 for a quaternion)
	size_t localSize_;
	std::shared_ptr<LocalParameterizationBase> parameterization_;
	bool constant_;
	std::string name_;
};

} //namespace confusion

#endif /* INCLUDE_CONFUSION_PARAMETERBASE_H_ */
