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

#ifndef CONFUSION_PRIORCOSTTEST_CPP_
#define CONFUSION_PRIORCOSTTEST_CPP_

#define OPT_DEBUG

#include <gtest/gtest.h>
#include "confusion/ParameterBase.h"
#include "confusion/PriorConstraint.h"
#include "confusion/StaticParameterVector.h"
//#include "include_test/ImuStateR.h"
#include "confusion/utilities/rotation_utils.h"

using namespace confusion;
const double tolerance = 5e-8;
static const int errorSize = 21;

void check_quats(Eigen::Quaterniond q1, Eigen::Quaterniond q2, Eigen::Vector4d dq_est, bool print = false) {
	//Print results
	Eigen::Quaterniond q2_est(q1.w()+dq_est(0),q1.x()+dq_est(1),q1.y()+dq_est(2),q1.z()+dq_est(3));

	if (print) {
		std::cout << "q1 =[" << q1.w() << "," << q1.x() << "," << q1.y() << "," << q1.z() << "]" << std::endl;
		std::cout << "q2 =[" << q2.w() << "," << q2.x() << "," << q2.y() << "," << q2.z() << "]" << std::endl;
		std::cout << "q2e=[" << q2_est.w() << "," << q2_est.x() << "," << q2_est.y() << "," << q2_est.z() << "]" << std::endl;
	}

	Eigen::Vector4d dq;
	dq << q2.w()-q1.w(), q2.x()-q1.x(), q2.y()-q1.y(), q2.z()-q1.z();
//	std::cout << "test: " << dq(0)-dq_est(0) << "," << dq(1)-dq_est(1) << "," <<
//			dq(2)-dq_est(2) << "," << dq(3)-dq_est(3) << std::endl;
	EXPECT_LT(fabs(dq(0)-dq_est(0)),tolerance);
	EXPECT_LT(fabs(dq(1)-dq_est(1)),tolerance);
	EXPECT_LT(fabs(dq(2)-dq_est(2)),tolerance);
	EXPECT_LT(fabs(dq(3)-dq_est(3)),tolerance);
}



TEST(priorCostTest, ShouldPass) {
	//Create a random state
//	auto state = std::make_shared<ImuStateR>(0.0);
//	state->T_w_i_.trans.setRandom();
//	state->T_w_i_.rot.coeffs().setRandom();
//	state->T_w_i_.rot.coeffs().normalize();
//	state->linVel_.setRandom();
//	state->accelBias_.setRandom();
//	state->gyroBias_.setRandom();

	std::vector<ParameterBase> stateParameters;
	Pose<double> T_w_i;
	T_w_i.trans.setRandom();
	T_w_i.rot.coeffs().setRandom();
	T_w_i.rot.coeffs().normalize();
	Eigen::Vector3d linVel;
	linVel.setRandom();
	Eigen::Vector3d accelBias;
	accelBias.setRandom();
	Eigen::Vector3d gyroBias;
	gyroBias.setRandom();
	stateParameters.emplace_back(ParameterBase(T_w_i.trans.data(), 3, "t_w_i"));
	stateParameters.back().setInitialConstraintWeighting(Eigen::Matrix3d::Random());
	stateParameters.emplace_back(ParameterBase(T_w_i.rot.coeffs().data(), 4, std::make_shared<QuatParam>(), "q_w_i"));
	stateParameters.back().setInitialConstraintWeighting(Eigen::Matrix3d::Random());
	stateParameters.emplace_back(ParameterBase(linVel.data(), 3, "linVel"));
	stateParameters.back().setInitialConstraintWeighting(Eigen::Matrix3d::Random());
	stateParameters.emplace_back(ParameterBase(accelBias.data(), 3, "b_a"));
	stateParameters.back().setInitialConstraintWeighting(Eigen::Matrix3d::Random());
	stateParameters.emplace_back(ParameterBase(gyroBias.data(), 3, "b_g"));
	stateParameters.back().setInitialConstraintWeighting(Eigen::Matrix3d::Random());

	//Create some dummy static parameters
	Eigen::Vector2d param2data;
	param2data.setRandom();
	Pose<double> paramPose;
	paramPose.trans.setRandom();
	paramPose.rot.coeffs().setRandom();
	paramPose.rot.coeffs().normalize();
	StaticParameterVector staticParameters;
	ParameterBase param2c(param2data.data(), 2, true);
	staticParameters.addParameter(param2c);
	ParameterBase transParam(paramPose.trans.data(), 3);
	transParam.setInitialConstraintWeighting(Eigen::Matrix3d::Random());
	staticParameters.addParameter(transParam);
	ParameterBase rotParam(paramPose.rot.coeffs().data(), 4, std::make_shared<QuatParam>());
	rotParam.setInitialConstraintWeighting(Eigen::Matrix3d::Random());
	staticParameters.addParameter(rotParam);

	//Create the PriorConstraint and add all of the parameters
	PriorConstraint priorConstraint;
	for (int i=0; i<stateParameters.size(); ++i) {
//		if (stateParameters[i].active_ && stateParameters[i].immediatelyAddToPrior_) {
#ifdef OPT_DEBUG
			std::cout << "Adding the first state to the prior constraint. i=" << i << std::endl;
#endif
			priorConstraint.addStateParameterAndActivate(stateParameters[i]);
//		}
	}
	priorConstraint.fixMarginalizedParams();
	priorConstraint.initialize();

	for (auto& iter: staticParameters) {
		if (//iter.second.active_ &&
				iter.second.immediatelyAddToPrior_ &&
				!iter.second.constant_) {
			//Add the parameter to the prior constraint the first time it goes active
			//todo Make this a separate function in the prior constraint?
			priorConstraint.addStaticParameter(iter.second);
#ifdef OPT_DEBUG
			std::cout << "Added static parameter with size " << iter.second.size_ <<
					" to the problem and immediately activated it." << std::endl;
#endif
		}
	}

	//Make sure that the prior constraint parameter sizes make sense
	EXPECT_EQ(priorConstraint.priorCostWeighting_.rows(),errorSize);
	EXPECT_EQ(priorConstraint.priorCostWeighting_.cols(),errorSize);
	EXPECT_EQ(priorConstraint.priorErrorOffset_.rows(),errorSize);

	//Set a random confidence in the prior parameters
	priorConstraint.priorCostWeighting_.setRandom();
	priorConstraint.priorErrorOffset_.setRandom();

//	//Add all parameters to the problem
//	for (int i=0; i<staticParameters.numParameters(); ++i)
//		staticParameters.addParameterToPrior(i);
//
//	Eigen::MatrixXd W(errorSize,errorSize);
////	W.setRandom();
//	W.setIdentity();
//
//	Eigen::VectorXd priorErrorOffset(errorSize);
//	priorErrorOffset.setRandom();
//	priorErrorOffset.setZero();

	//Create the prior cost
	PriorCost* priorCost = priorConstraint.createPriorCost();
//	PriorCost priorCost(state->parameters_, staticParameters, W, priorErrorOffset);

	//Compute the cost
//	std::vector<const double*> priorParams;
//	for (auto stateParam: state->parameters_) {
//		if (!stateParam.constant_)
//			priorParams.push_back(stateParam.data_);
//	}
//	for (const auto &index: staticParameters.priorParameterIndices_) {
//		if (!staticParameters[index].constant_)
//			priorParams.push_back(staticParameters[index].data_);
//	}

	Eigen::VectorXd e(errorSize);

	std::vector<double*> jacobians;
	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dt;
	Eigen::Matrix<double,errorSize,4,Eigen::RowMajor> de_dq;
	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dv;
	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dba;
	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dbg;
//	Eigen::Matrix<double,errorSize,2,Eigen::RowMajor> de_dp2;
	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dpt;
	Eigen::Matrix<double,errorSize,4,Eigen::RowMajor> de_dpq;
	jacobians.push_back(de_dt.data());
	jacobians.push_back(de_dq.data());
	jacobians.push_back(de_dv.data());
	jacobians.push_back(de_dba.data());
	jacobians.push_back(de_dbg.data());
//	jacobians.push_back(nullptr); //de_dp2.data());
	jacobians.push_back(de_dpt.data());
	jacobians.push_back(de_dpq.data());

	priorCost->Evaluate(priorConstraint.priorParams_.data(),e.data(),jacobians.data());

	//Perturb the estimated parameters
	Eigen::Vector3d dt(Eigen::Vector3d::Random());
	dt *= 1e-6;
	T_w_i.trans += dt;

	Eigen::Vector4d dq(Eigen::Vector4d::Random());
	dq *= 1e-6;
	T_w_i.rot.coeffs() += dq;

	Eigen::Vector3d dpt(Eigen::Vector3d::Random());
	dpt *= 1e-6;
	paramPose.trans += dpt;

	Eigen::Vector4d dpq(Eigen::Vector4d::Random());
	dpq *= 1e-6;
	paramPose.rot.coeffs() += dpq;

	Eigen::VectorXd e_pert(errorSize);
	priorCost->Evaluate(priorConstraint.priorParams_.data(),e_pert.data(),nullptr);

	Eigen::VectorXd de_est = de_dt * dt + de_dq * dq + de_dpt * dpt + de_dpq * dpq;
	std::cout << "de = " << (e_pert-e).transpose() << "\nde_est = " << de_est.transpose() << std::endl;

//	Eigen::Vector3d dqm = -dq;
//	T_w_i_.rot.coeffs() -= dq; //T_w_i_.rot = quaternionBoxPlus(T_w_i_.rot, dqm);
}

int main(int argc, char** argv) {
	srand(time(NULL));

//	//Create a random state
//	auto state = std::make_shared<ImuStateR>(0.0);
//	state->T_w_i_.trans.setRandom();
//	state->T_w_i_.rot.coeffs().setRandom();
//	state->T_w_i_.rot.coeffs().normalize();
//	state->linVel_.setRandom();
//	state->accelBias_.setRandom();
//	state->gyroBias_.setRandom();
//
//	//Create some dummy static parameters
//	//todo Test a constant parameter as well next!
//	Eigen::Vector2d param2;
//	param2.setRandom();
//	Pose<double> paramPose;
//	paramPose.trans.setRandom();
//	paramPose.rot.coeffs().setRandom();
//	paramPose.rot.coeffs().normalize();
//	StaticParameterVector staticParameters;
//	staticParameters.addParameter(ParameterBase(param2.data(), 2, true));
//	staticParameters.addParameter(ParameterBase(paramPose.trans.data(), 3));
//	staticParameters.addParameter(ParameterBase(paramPose.rot.coeffs().data(), 4, std::make_shared<QuatParam>()));
//
//	//Add all parameters to the  problem
//	for (int i=0; i<staticParameters.numParameters(); ++i)
//		staticParameters.addParameterToPrior(i);
//
//	Eigen::MatrixXd W(errorSize,errorSize);
////	W.setRandom();
//	W.setIdentity();
//
//	Eigen::VectorXd priorErrorOffset(errorSize);
//	priorErrorOffset.setRandom();
//	priorErrorOffset.setZero();
//
//	//Create the prior cost
//	PriorCost priorCost(state->parameters_, staticParameters, W, priorErrorOffset);
//
//	//Compute the cost
//	std::vector<const double*> priorConstraint.priorParams_;
//	for (auto stateParam: state->parameters_) {
//		if (!stateParam.constant_)
//			priorParams.push_back(stateParam.data_);
//	}
//	for (const auto &index: staticParameters.priorParameterIndices_) {
//		if (!staticParameters[index].constant_)
//			priorParams.push_back(staticParameters[index].data_);
//	}
//
//	Eigen::VectorXd e(errorSize);
//
//	std::vector<double*> jacobians;
//	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dt;
//	Eigen::Matrix<double,errorSize,4,Eigen::RowMajor> de_dq;
//	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dv;
//	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dba;
//	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dbg;
////	Eigen::Matrix<double,errorSize,2,Eigen::RowMajor> de_dp2;
//	Eigen::Matrix<double,errorSize,3,Eigen::RowMajor> de_dpt;
//	Eigen::Matrix<double,errorSize,4,Eigen::RowMajor> de_dpq;
//	jacobians.push_back(de_dt.data());
//	jacobians.push_back(de_dq.data());
//	jacobians.push_back(de_dv.data());
//	jacobians.push_back(de_dba.data());
//	jacobians.push_back(de_dbg.data());
////	jacobians.push_back(nullptr); //de_dp2.data());
//	jacobians.push_back(de_dpt.data());
//	jacobians.push_back(de_dpq.data());
//
//	priorCost->Evaluate(priorParams.data(),e.data(),jacobians.data());
//
//state->T_w_i_.print("T_w_i_in");
//	//Perturb the estimated parameters
//	Eigen::Vector3d dt(Eigen::Vector3d::Random());
//	dt *= 1e-6;
//	state->T_w_i_.trans += dt;
//
//	Eigen::VectorXd e_pert(errorSize);
//	priorCost->Evaluate(priorParams.data(),e_pert.data(),nullptr);
//
//	Eigen::VectorXd de_est = de_dt * dt;
//	std::cout << "\n\ntrans: de = " << (e_pert-e).transpose() << "\nde_est = " << de_est.transpose() << std::endl;
//
//	state->T_w_i_.trans -= dt;
//
//
//	Eigen::Quaterniond q_orig = state->T_w_i_.rot;
//	Eigen::Vector3d ddq(Eigen::Vector3d::Random());
//	ddq *= 1e-6;
//	state->T_w_i_.rot = quaternionBoxPlus(state->T_w_i_.rot, ddq);
//	Eigen::Vector4d dq = state->T_w_i_.rot.coeffs() - q_orig.coeffs(); //(Eigen::Vector4d::Random());
////	dq *= 1e-6;
////	state->T_w_i_.rot.coeffs() += dq; //quaternionBoxPlus(state->T_w_i_.rot, dq);
//	std::cout << "ddq: " << ddq.transpose() << "; dq: " << dq.transpose() << std::endl;
//
//	priorCost->Evaluate(priorParams.data(),e_pert.data(),nullptr);
//
//	de_est = de_dq * dq;
//	std::cout << "\n\nrot: de = " << (e_pert-e).transpose() << "\nde_est = " << de_est.transpose() << std::endl;
//
////	Eigen::Vector3d dqm = -dq;
//	state->T_w_i_.rot.coeffs() -= dq; //state->T_w_i_.rot = quaternionBoxPlus(state->T_w_i_.rot, dqm);
//
//state->T_w_i_.print("T_w_i_out");


//	Eigen::Vector3d dq(Eigen::Vector3d::Random());
//	dq *= 1e-6;
//	state->T_w_i_.rot = quaternionBoxPlus(state->T_w_i_.rot, dq);

//	Eigen::Vector2d param2_pert;
//	param2 += Eigen::Vector2d(0.1,0.1);

	//todo Perturb the paramPose
//	paramPose.trans += Eigen::Vector3d(0.1,0.1,0.1);
//	paramPose.rot = quaternionBoxPlus(paramPose.rot, Eigen::Vector3d(0.1,0.1,0.1));

//	Pose<double> paramPose_pert;
//	paramPose_pert.trans.setRandom();
//	paramPose_pert.rot.coeffs().setRandom();
//	paramPose_pert.rot.coeffs().normalize();
//	std::vector<ParameterBase> staticParameters_pert;
//	staticParameters_pert.push_back(ParameterBase(param2_pert.data(), 2, true));
//	staticParameters_pert.push_back(ParameterBase(paramPose_pert.trans.data(), 3));
//	staticParameters_pert.push_back(ParameterBase(paramPose_pert.rot.coeffs().data(), 4, std::make_shared<QuatParam>()));

	//Compute the perturbed cost
//	Eigen::VectorXd e_pert(errorSize);
//	priorCost->Evaluate(priorParams.data(),e_pert.data(),nullptr);
//std::cout << "Done Evaluating" << std::endl;

//	std::cout << "e: " << e.transpose() << std::endl;
//	std::cout << "e_out: " << e_out.transpose() << std::endl;
//	std::cout << "e_pert: " << e_pert.transpose() << std::endl;
//
//	std::cout << "de_dt: " << de_dt << std::endl;
//	std::cout << "de_dq: " << de_dq << std::endl;
////	std::cout << "de_dp2: " << de_dp2 << std::endl;
//	std::cout << "de_dpq: " << de_dpq << std::endl;

//	Eigen::VectorXd de_est = de_dt * dt;
//	std::cout << "de = " << (e_pert-e).transpose() << "\nde_est = " << de_est.transpose() << std::endl;


	//todo Try evaluating the prior cost in a ceres::Problem


	std::cout.precision(10);

    testing::InitGoogleTest(&argc, argv);

    return RUN_ALL_TESTS();
}


#endif /* CONFUSION_PRIORCOSTTEST_CPP_ */
