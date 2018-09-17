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

#ifndef INCLUDE_CONFUSION_EXAMPLES_PAMMCALIBRATION_H_
#define INCLUDE_CONFUSION_EXAMPLES_PAMMCALIBRATION_H_

#include <confusion/utilities/imu_utils.h>
#include <Eigen/Core>
#include <ros/package.h>
#include "confusion/models/TagMeas.h"
//#include "ifmini_est/BaseMotionModel.h"

struct PammCalibration {
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

	void initialize() {
		imuCalibration_.cov_imu_nominal_.setIdentity();
		imuCalibration_.cov_imu_nominal_.block<3,3>(0,0) *= wi_stddev_*wi_stddev_;
		imuCalibration_.cov_imu_nominal_.block<3,3>(3,3) *= ai_stddev_*ai_stddev_;
		imuCalibration_.cov_imu_nominal_.block<3,3>(6,6) *= bg_stddev_*bg_stddev_;
		imuCalibration_.cov_imu_nominal_.block<3,3>(9,9) *= ba_stddev_*ba_stddev_;

		imuCalibration_.g_w_ << 0.0, 0.0, imuCalibration_.gravityMagnitude_;

		cov_q_.setIdentity();
		cov_q_ *= odometry_stddev_*odometry_stddev_;

		tagMeasCalibration_[0].w_cx_ = 1.0 / tag_corner_stddev_;
		tagMeasCalibration_[0].w_cy_ = 1.0 / tag_corner_stddev_;
		tagMeasCalibration_[1].w_cx_ = 1.0 / tag_corner_stddev_;
		tagMeasCalibration_[1].w_cy_ = 1.0 / tag_corner_stddev_;

		double s = tagMeasCalibration_[0].tagSize_ / 2.0;
		tagMeasCalibration_[0].t_t_corner_[0] = Eigen::Vector3d(-s,-s,0.0);
		tagMeasCalibration_[0].t_t_corner_[1] = Eigen::Vector3d(s,-s,0.0);
		tagMeasCalibration_[0].t_t_corner_[2] = Eigen::Vector3d(s,s,0.0);
		tagMeasCalibration_[0].t_t_corner_[3] = Eigen::Vector3d(-s,s,0.0);
		tagMeasCalibration_[1].t_t_corner_ = tagMeasCalibration_[0].t_t_corner_;

		initialized_ = true;

//		bmmCalibration_.T_saa_b_ = confusion::Pose<double>(0.0, 0.24, -0.3, 0.707107, 0, 0, -0.707107);
//		bmmCalibration_.T_saa_b_.rot.normalize();
//
//		bmmCalibration_.cov_Twb_stationary.setIdentity();
//		bmmCalibration_.cov_Twb_stationary *= bmm_cov_stationary_unactuated;
//		bmmCalibration_.cov_Twb_stationary(2,2) = bmm_cov_stationary_actuated;
//		bmmCalibration_.cov_Twb_stationary(3,3) = bmm_cov_stationary_actuated;
//
//		bmmCalibration_.cov_Twb_moving.setIdentity();
//		bmmCalibration_.cov_Twb_moving *= bmm_cov_moving_unactuated;
//		bmmCalibration_.cov_Twb_moving(2,2) = bmm_cov_moving_actuated;
//		bmmCalibration_.cov_Twb_moving(3,3) = bmm_cov_moving_actuated;
	}

	bool initialized_ = false;

	double wi_stddev_;
	double ai_stddev_;
	double bg_stddev_;
	double ba_stddev_;
	double tag_corner_stddev_;
	double odometry_stddev_;

	double twi_init_stddev; //[m]
	double qwi_init_stddev; //[rad]
	double vwi_init_stddev; //[m/s]
	double ba_init_stddev; //[m/s2] 0.0001 seems to work on slow datafile
	double bg_init_stddev; //[rad/s] 0.0001 seems to work on slow datafile
//	double ftr_init_stddev; //[rad] 0.001 seems to work on slow datafile
	double t_c_i_init_stddev; //[m]
	double q_c_i_init_stddev; //[rad]
	double b_q_init_stddev;

	//These are set with initialize()
	Eigen::Matrix<double,6,6> cov_q_;

	confusion::TagMeasCalibration tagMeasCalibration_[2];
	confusion::ImuCalibration imuCalibration_; //There are no different calibrations between the two IMUs

//	BaseMotionModelCalibration bmmCalibration_;
	double bmm_cov_stationary_actuated;
	double bmm_cov_moving_actuated;
	double bmm_cov_stationary_unactuated;
	double bmm_cov_moving_unactuated;
};

void writePammCalibration(std::vector<std::shared_ptr<confusion::Tag>> tagVector,
		std::map<int,int> tagIdMap,
		confusion::Pose<double> T_b_ib,
		confusion::Pose<double> T_ie_e,
		Eigen::Matrix<double,4,1> b_q,
		Eigen::Matrix<double,2,1> gravity_rot) {
	std::string fname = ros::package::getPath("ifmini_est") + "/ifminiCalibration.txt";
	std::ofstream file(fname);

	//Write the tag poses
	for (auto tagIdIter = tagIdMap.begin(); tagIdIter != tagIdMap.end(); ++tagIdIter) {
		file << tagIdIter->first << " " << tagVector[tagIdIter->second]->T_w_t_.trans(0) << " " << tagVector[tagIdIter->second]->T_w_t_.trans(1) << " " << tagVector[tagIdIter->second]->T_w_t_.trans(2) << " " <<
				tagVector[tagIdIter->second]->T_w_t_.rot.w() << " " << tagVector[tagIdIter->second]->T_w_t_.rot.x() << " " << tagVector[tagIdIter->second]->T_w_t_.rot.y() << " " << tagVector[tagIdIter->second]->T_w_t_.rot.z() << "\n";
		std::cout << "Tag " << tagIdIter->first << std::endl;
		tagVector[tagIdIter->second]->T_w_t_.print("T_w_t");
	}
	file << "donetags\n";

	//Write the extrinsic cal
	file << "T_b_ib " << T_b_ib.trans(0) << " " << T_b_ib.trans(1) << " " << T_b_ib.trans(2) << " " <<
				T_b_ib.rot.w() << " " << T_b_ib.rot.x() << " " << T_b_ib.rot.y() << " " << T_b_ib.rot.z() << "\n";
	file << "T_ie_e " << T_ie_e.trans(0) << " " << T_ie_e.trans(1) << " " << T_ie_e.trans(2) << " " <<
				T_ie_e.rot.w() << " " << T_ie_e.rot.x() << " " << T_ie_e.rot.y() << " " << T_ie_e.rot.z() << "\n";
	file << "b_q " << b_q(0) << " " << b_q(1) << " " << b_q(2) << " " << b_q(3) << "\n";
	file << "gravity_rot " << gravity_rot(0) << " " << gravity_rot(1);

	file.close();

	std::cout << "Wrote IFmini calibration to " << fname << std::endl;
}

void readPammCalibration(std::vector<std::shared_ptr<confusion::Tag>>& tagVector,
		std::map<int,int>& tagIdMap,
		confusion::Pose<double>& T_b_ib,
		confusion::Pose<double>& T_ie_e,
		Eigen::Matrix<double,4,1>& b_q,
		Eigen::Matrix<double,2,1>& gravity_rot) {
	std::string fname = ros::package::getPath("ifmini_est") + "/ifminiCalibration.txt";
	std::cout << "Reading IFmini calibration from " << fname << std::endl;
	std::ifstream file(fname,std::ios::in);

	if (!file.good()) {
		std::cout << "ERROR: Unable to open the pamm calibration file to load the calibration!" << std::endl;
		return;
	}

	char line[200];
	char delimiters[] = " ";
	while (file.good()) {
		file.getline(line, sizeof(line));
		char* token = strtok(line, delimiters);
		if (strcmp(token,"donetags") == 0) {
			break;
		}
		else {
			if (token == NULL) {
				std::cout << "Error in readPammCalibration. Got a NULL token when expecting a tag pose or donetags" << std::endl;
				return;
			}
			int tagId = atoi(token);
			tagIdMap[tagId] = tagVector.size();
			Eigen::Matrix<double,7,1> poseData;
			for (int i=0; i<7; ++i) {
				token = strtok(NULL, delimiters);
				if (token == NULL) {
					std::cout << "Error in readPammCalibration. Got a NULL token when reading the " << i << "-th element of a tag pose" << std::endl;
					return;
				}
				else
					poseData(i) = atof(token);
			}
			tagVector.push_back(std::make_shared<confusion::Tag>(tagId,
					confusion::Pose<double>(poseData(0),poseData(1),poseData(2),poseData(3),poseData(4),poseData(5),poseData(6))));
			tagVector.back()->T_w_t_.rot.normalize();
			tagVector.back()->initialized_ = true;
			std::cout << "Initialized tag " << tagId << " to:";
			tagVector.back()->T_w_t_.print();
		}
	}

	//Get T_b_ib
	if (!file.good()) {
		std::cout << "ERROR: End of the calibration file after reading the tag poses?" << std::endl;
		return;
	}
	file.getline(line, sizeof(line));
	char* token = strtok(line, delimiters);
	if (token == NULL) {
		std::cout << "Error in readPammCalibration. Got a NULL token when expecting T_b_ib" << std::endl;
		return;
	}
	else if (strcmp(token,"T_b_ib") != 0) {
		std::cout << "Error in readPammCalibration. Expected T_b_ib but got: " << token << std::endl;
		return;
	}
	Eigen::Matrix<double,7,1> poseData;
	for (int i=0; i<7; ++i) {
		token = strtok(NULL, delimiters);
		if (token == NULL) {
			std::cout << "Error in readPammCalibration. Got a NULL token when reading the " << i << "-th element of T_b_ib" << std::endl;
			return;
		}
		else
			poseData(i) = atof(token);
	}
	T_b_ib = confusion::Pose<double>(poseData(0),poseData(1),poseData(2),poseData(3),poseData(4),poseData(5),poseData(6));
	T_b_ib.rot.normalize();
	T_b_ib.print("T_b_ib IC");

	//Get T_ie_e
	if (!file.good()) {
		std::cout << "End of file after reading T_b_ib?" << std::endl;
		return;
	}
	file.getline(line, sizeof(line));
	token = strtok(line, delimiters);
	if (token == NULL) {
		std::cout << "Error in readPammCalibration. Got a NULL token when expecting T_ie_e" << std::endl;
		return;
	}
	else if (strcmp(token,"T_ie_e") != 0) {
		std::cout << "Error in readPammCalibration. Expected T_ie_e but got: " << token << std::endl;
		return;
	}
	for (int i=0; i<7; ++i) {
		token = strtok(NULL, delimiters);
		if (token == NULL) {
			std::cout << "Error in readPammCalibration. Got a NULL token when reading the " << i << "-th element of T_ie_e" << std::endl;
			return;
		}
		else
			poseData(i) = atof(token);
	}
	T_ie_e = confusion::Pose<double>(poseData(0),poseData(1),poseData(2),poseData(3),poseData(4),poseData(5),poseData(6));
	T_ie_e.rot.normalize();
	T_ie_e.print("T_ie_e IC");

	//Get b_q
	if (!file.good()) {
		std::cout << "End of file after reading T_ie_e?" << std::endl;
		return;
	}
	file.getline(line, sizeof(line));
	token = strtok(line, delimiters);
	if (token == NULL) {
		std::cout << "Error in readPammCalibration. Got a NULL token when expecting b_q" << std::endl;
		return;
	}
	else if (strcmp(token,"b_q") != 0) {
		std::cout << "Error in readPammCalibration. Expected b_q but got: " << token << std::endl;
		return;
	}
	for (int i=0; i<4; ++i) {
		token = strtok(NULL, delimiters);
		if (token == NULL) {
			std::cout << "Error in readPammCalibration. Got a NULL token when reading the " << i << "-th element of b_q" << std::endl;
			return;
		}
		else
			b_q(i) = atof(token);
	}
	std::cout << "b_q IC: " << b_q.transpose() << std::endl;

	//Get gravity_rot
	if (!file.good()) {
		std::cout << "End of file after reading T_ie_e?" << std::endl;
		return;
	}
	file.getline(line, sizeof(line));
	token = strtok(line, delimiters);
	if (token == NULL) {
		std::cout << "Error in readPammCalibration. Got a NULL token when expecting gravity_rot" << std::endl;
		return;
	}
	else if (strcmp(token,"gravity_rot") != 0) {
		std::cout << "Error in readPammCalibration. Expected gravity_rot but got: " << token << std::endl;
		return;
	}
	for (int i=0; i<2; ++i) {
		token = strtok(NULL, delimiters);
		if (token == NULL) {
			std::cout << "Error in readPammCalibration. Got a NULL token when reading the " << i << "-th element of gravity_rot" << std::endl;
			return;
		}
		else
			gravity_rot(i) = atof(token);
	}
	std::cout << "gravity_rot IC: " << gravity_rot.transpose() << std::endl;
}

void readTagPoses(std::vector<confusion::Pose<double>>& tagPoses, std::vector<int>& tagIds) {
	std::string fname = ros::package::getPath("ifmini_est") + "/ifminiCalibration.txt";
	std::cout << "Reading tag map from " << fname << std::endl;
	std::ifstream file(fname,std::ios::in);

	if (!file.good()) {
		std::cout << "ERROR: Unable to open the pamm calibration file to load the calibration!" << std::endl;
		return;
	}

	char line[200];
	char delimiters[] = " ";
	while (file.good()) {
		file.getline(line, sizeof(line));
		char* token = strtok(line, delimiters);
		if (strcmp(token,"donetags") == 0) {
			break;
		}
		else {
			if (token == NULL) {
				std::cout << "Error in readPammCalibration. Got a NULL token when expecting a tag pose or donetags" << std::endl;
				return;
			}
			int tagId = atoi(token);
			Eigen::Matrix<double,7,1> poseData;
			for (int i=0; i<7; ++i) {
				token = strtok(NULL, delimiters);
				if (token == NULL) {
					std::cout << "Error in readPammCalibration. Got a NULL token when reading the " << i << "-th element of a tag pose" << std::endl;
					return;
				}
				else
					poseData(i) = atof(token);
			}
			tagPoses.push_back(confusion::Pose<double>(poseData(0),poseData(1),poseData(2),poseData(3),poseData(4),poseData(5),poseData(6)));
			tagIds.push_back(tagId);
		}
	}
	std::cout << "Read " << tagPoses.size() << " tag poses from the calibration file" << std::endl;
}


#endif /* INCLUDE_CONFUSION_EXAMPLES_PAMMCALIBRATION_H_ */
