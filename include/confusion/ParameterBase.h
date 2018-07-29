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
#include "confusion/utilities/rotation_utils.h"
#include "confusion/utilities/distances.h"


//todo Could template on the local and global sizes to make the Jacobians fixed size

/**
 * @brief Define a local parameterization for a parameter block.
 *
 * A base class for parameter block local parameterizations. This extends the
 * LocalParameterization of Ceres (see the relevent section of their documentation)
 * to also include a boxMinus function for use to express the change in parameters
 * in local space in the PriorCost. See QuatParam and its unit tests for an
 * example implementation and usage.
 */
class LocalParameterizationBase : public ceres::LocalParameterization {
public:
	/**
	 * @brief Effectively computes the distance between two parameter values in
	 * 			local (tangent) space.
	 * @param xi
	 * @param xj
	 * @param xi_minus_xj
	 */
	virtual void boxMinus(const double* xi, const double* xj,
			double* xi_minus_xj) const = 0;

	virtual Eigen::MatrixXd boxMinusJacobian(double const* xi, double const* xj) const = 0;
};

class QuatParam : public LocalParameterizationBase {
public:
	~QuatParam() {}

	bool Plus(const double* x_raw, const double* delta_raw, double* x_plus_delta_raw) const {
		const Eigen::Quaterniond x(x_raw);
		const Eigen::Vector3d delta(delta_raw);

		Eigen::Map<Eigen::Quaterniond> x_plus_delta(x_plus_delta_raw);

		x_plus_delta = confusion::quaternionBoxPlus<double>(x, delta);

		return true;
	}

	bool ComputeJacobian(const double* x, double* jacobian) const {
		Eigen::Quaterniond q(x);
		Eigen::Map<Eigen::Matrix<double,4,3,Eigen::RowMajor> > dq_ddq(jacobian);

		dq_ddq = confusion::quaternionBoxPlusJacob(q);

		//Note that this gives the jacobian in order [x,y,z,w] to reflect eigen's underlying data structure
//		jacobian[0] =  x[3]; jacobian[1]  =  x[2]; jacobian[2]   = -x[1];  // x
//		jacobian[3] = -x[2]; jacobian[4]  =  x[3]; jacobian[5]   =  x[0];  // y
//		jacobian[6] =  x[1]; jacobian[7]  = -x[0]; jacobian[8]   =  x[3];  // z
//		jacobian[9] = -x[0]; jacobian[10] = -x[1]; jacobian[11] = -x[2];  // w
		return true;
	}

	int GlobalSize() const { return 4; }
    int LocalSize() const { return 3; }

    //todo There is a minus factor mismatch between the boxPlus and boxMinus, though that shouldn't impact solver performance
    //todo Make the rotation library functions take raw pointers?
    void boxMinus(double const* xi, double const* xj, double* dist) const {
    	const Eigen::Quaterniond qi(xi);
    	const Eigen::Quaterniond qj(xj);
//std::cout << "qi: " << qi.coeffs().transpose() << "\nqj: " << qj.coeffs().transpose() << std::endl;
    	confusion::QuatDistance(qi, qj, dist);
    }

    //todo Could make this statically sized via templates?
    //todo Go back to using the library functions?
    Eigen::MatrixXd boxMinusJacobian(double const* xi, double const* xj) const {
    	const Eigen::Quaterniond qi(xi);
    	const Eigen::Quaterniond qj(xj);

    	//This function only really needs qi. Make it more efficient?
//    	return calc_de_dq_right(qi, qj);

    	//I copied the code in here because it needs to return the derivative in [x,y,z,w]
    	//order for generality in confusion
    	Eigen::MatrixXd j(3,4);
		j << 	-qi.w(), qi.z(), -qi.y(), qi.x(),
				-qi.z(), -qi.w(), qi.x(), qi.y(),
				qi.y(), -qi.x(), -qi.w(), qi.z();
		j *= 2.0;

		return j;
    }
};

class FixedYawParameterization : public LocalParameterizationBase {
public:
	~FixedYawParameterization() {}

	bool Plus(const double* x_raw, const double* delta_raw, double* x_plus_delta_raw) const {
		//q' = dqx * dqy * q = dq * q

		const Eigen::Map<const Eigen::Quaterniond> q_in(x_raw);

		double phi_x = delta_raw[0] / 2.0;
		double phi_y = delta_raw[1] / 2.0;
		Eigen::Quaterniond dqx(cos(phi_x),sin(phi_x),0.0,0.0);
		Eigen::Quaterniond dqy(cos(phi_y),0.0,sin(phi_y),0.0);

		Eigen::Map<Eigen::Quaterniond> x_plus_delta(x_plus_delta_raw);

		x_plus_delta = dqx * dqy * q_in;

		return true;
	}

	bool ComputeJacobian(const double* x, double* jacobian) const
	{
		const Eigen::Map<const Eigen::Quaterniond> q_in(x);

		//This is the 2nd and 3rd cols of QuatProduct_jacob_left
		//The Jacobian is given in [x,y,z,w] row order.
		Eigen::Map<Eigen::Matrix<double,4,2,Eigen::RowMajor> > dq_dp(jacobian);
		dq_dp << 	 q_in.w(),  q_in.z(),
					-q_in.z(),  q_in.w(),
					 q_in.y(), -q_in.x(),
					-q_in.x(), -q_in.y();
		dq_dp *= 0.5;

		return true;
	}

	int GlobalSize() const { return 4; }
    int LocalSize() const { return 2; }

    void boxMinus(double const* xi, double const* xj, double* dist) const {
    	const Eigen::Quaterniond qi(xi);
    	const Eigen::Quaterniond qj(xj);

    	Eigen::Vector3d dist_;
    	confusion::QuatDistance(qj, qi, dist_.data());
//    	QuatDistance(qi.conjugate(), qj.conjugate(), dist_.data());
//std::cout << "FixedYaw boxMinus dist: " << dist_.transpose() << std::endl;
//    	if (fabs(dist_(2)) > 1e-10) //Why does this threshold have to be so high? The locality of QuatDistance?
//    		std::cout << "ERROR: FixedYaw boxMinus gave a non-zero distance in the z-direction!?" << std::endl;

    	dist[0] = dist_(0);
    	dist[1] = dist_(1);
    }

    Eigen::MatrixXd boxMinusJacobian(double const* xi, double const* xj) const {
    	const Eigen::Quaterniond qi(xi);
    	const Eigen::Quaterniond qj(xj);

    	//This function only really needs qi. Make it more efficient?
//    	return calc_de_dq_right(qi, qj);

    	//I copied the code in here because it needs to return the derivative in [x,y,z,w]
    	//order for generality in confusion
    	Eigen::MatrixXd j(2,4);
//		j << 	-qi.w(), qi.z(), -qi.y(), qi.x(),
//				-qi.z(), -qi.w(), qi.x(), qi.y();

		//Negated x,y,z because of the conjugates added above
//		j << 	-qi.w(), -qi.z(), qi.y(), -qi.x(),
//				qi.z(), -qi.w(), -qi.x(), -qi.y();
//		j << 	qi.w(), qi.z(), -qi.y(), -qi.x(),
//				-qi.z(), qi.w(), qi.x(), -qi.y();

		j << 	qi.w(), -qi.z(), qi.y(), -qi.x(),
				qi.z(), qi.w(), -qi.x(), -qi.y();

		j *= 2.0;

		return j;
    }
};

//This does not take ownership of the parameter data
class ParameterBase {
public:
	ParameterBase(double* data, size_t size, std::shared_ptr<LocalParameterizationBase> parameterization,
			bool constant, const char * name): ParameterBase(data, size, parameterization, constant, std::string(name)) {}
	ParameterBase(double* data, size_t size, std::shared_ptr<LocalParameterizationBase> parameterization = nullptr,
			bool constant = false, std::string name = ""):
		data_(data), size_(size), parameterization_(parameterization), constant_(constant), name_(name) {
		if (parameterization_)
			localSize_ = parameterization_->LocalSize();
		else
			localSize_ = size_;
	}


	// ! Constructor type for name needs to be char*, otherwise
	// ParameterBase(data, 1, nullptr, "asdf") is interpreted as ParameterBase(double*, size_t, bool)
	ParameterBase(double* data, size_t size, const char* name) : ParameterBase(data, size, std::string(name)) { }
	ParameterBase(double* data, size_t size, std::string name) :
		data_(data), size_(size), parameterization_(nullptr), constant_(false), name_(name) {
		if (parameterization_)
			localSize_ = parameterization_->LocalSize();
		else
			localSize_ = size_;
	}

	ParameterBase(double* data, size_t size, std::shared_ptr<LocalParameterizationBase> parameterization,
			const char* name, bool constant = false) : ParameterBase(data, size, parameterization, std::string(name), constant) {}
	ParameterBase(double* data, size_t size, std::shared_ptr<LocalParameterizationBase> parameterization,
			std::string name, bool constant = false) :
				data_(data), size_(size), parameterization_(parameterization), constant_(constant), name_(name) {
		if (parameterization_)
			localSize_ = parameterization_->LocalSize();
		else
			localSize_ = size_;
	}


	ParameterBase(double* data, size_t size, bool constant):
		data_(data), size_(size), localSize_(size), parameterization_(nullptr), constant_(constant) { }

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
		ParameterBase param(data, size_, parameterization_, constant_);
		param.name_ = name_;

		//Copy over the values of the parameter
		for (int i=0; i<size_; ++i)
			data[i] = data_[i];

		//Copy over the internal state
//		param.active_ = active_; Don't copy the active state, because the new state will not have the same linked measurements!
		param.immediatelyAddToPrior_ = immediatelyAddToPrior_;
		param.initialConstraintWeighting_ = initialConstraintWeighting_;
//		param.priorConstraintActive_ = priorConstraintActive_; Don't copy the prior constraint state, since state parameters will only be added to the prior later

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

	double* data_;
	size_t size_; //The size of the parameter before applying the local parameterization (e.g. 4 for a quaternion)
	size_t localSize_;
	std::shared_ptr<LocalParameterizationBase> parameterization_; //Would be nice not to have this here to avoid the ceres dependency. Also, does ceres have to take ownership of the parameterization?
	bool constant_;
	bool active_ = false;

	bool immediatelyAddToPrior_ = false;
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
