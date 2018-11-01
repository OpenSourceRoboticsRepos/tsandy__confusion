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

#ifndef INCLUDE_CONFUSION_EXAMPLES_SOLVERPARAMETERS_H_
#define INCLUDE_CONFUSION_EXAMPLES_SOLVERPARAMETERS_H_

#include <Eigen/Core>
#include <confusion/utilities/imu_utils.h>
#include "confusion/models/TagMeas.h"

struct SolverParameters {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  void initialize() {
    imuCalibration_.cov_imu_nominal_.setIdentity();
    imuCalibration_.cov_imu_nominal_.block<3, 3>(0, 0) *= wi_stddev_ * wi_stddev_;
    imuCalibration_.cov_imu_nominal_.block<3, 3>(3, 3) *= ai_stddev_ * ai_stddev_;
    imuCalibration_.cov_imu_nominal_.block<3, 3>(6, 6) *= bg_stddev_ * bg_stddev_;
    imuCalibration_.cov_imu_nominal_.block<3, 3>(9, 9) *= ba_stddev_ * ba_stddev_;

    imuCalibration_.g_w_ << 0.0, 0.0, imuCalibration_.gravityMagnitude_;

    tagMeasCalibration_.w_cx_ = 1.0 / tag_corner_stddev_;
    tagMeasCalibration_.w_cy_ = 1.0 / tag_corner_stddev_;

    initialized_ = true;

    double s = tagMeasCalibration_.tagSize_ / 2.0;
    tagMeasCalibration_.t_t_corner_[0] = Eigen::Vector3d(-s, -s, 0.0);
    tagMeasCalibration_.t_t_corner_[1] = Eigen::Vector3d(s, -s, 0.0);
    tagMeasCalibration_.t_t_corner_[2] = Eigen::Vector3d(s, s, 0.0);
    tagMeasCalibration_.t_t_corner_[3] = Eigen::Vector3d(-s, s, 0.0);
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
  double ba_init_stddev; //[m/s2]
  double bg_init_stddev; //[rad/s]
//	double ftr_init_stddev; //[rad]
  double t_c_i_init_stddev; //[m]
  double q_c_i_init_stddev; //[rad]

  confusion::TagMeasCalibration tagMeasCalibration_;
  confusion::ImuCalibration imuCalibration_;
};

void readTagPoses(const std::string &fname,
                  std::vector<std::shared_ptr<confusion::Tag>> &tagVector,
                  std::map<int, int> &tagIdMap) {
  std::cout << "Reading tag map from " << fname << std::endl;
  std::ifstream file(fname, std::ios::in);

  if (!file.good()) {
    std::cout << "ERROR: Unable to open the pamm calibration file to load the calibration!" << std::endl;
    return;
  }

  char line[200];
  char delimiters[] = " ";
  while (file.good()) {
    file.getline(line, sizeof(line));
    char *token = strtok(line, delimiters);
    if (strcmp(token, "donetags") == 0) {
      break;
    } else {
      if (token == NULL) {
        std::cout << "Error in readTagPoses. Got a NULL token when expecting a tag pose or donetags" << std::endl;
        return;
      }
      int tagId = atoi(token);
      tagIdMap[tagId] = tagVector.size();
      Eigen::Matrix<double, 7, 1> poseData;
      for (int i = 0; i < 7; ++i) {
        token = strtok(NULL, delimiters);
        if (token == NULL) {
          std::cout << "Error in readPammCalibration. Got a NULL token when reading the " << i
                    << "-th element of a tag pose" << std::endl;
          return;
        } else
          poseData(i) = atof(token);
      }
      tagVector.push_back(std::shared_ptr<confusion::Tag>(new confusion::Tag(tagId,
                                                           confusion::Pose<double>(poseData(0),
                                                                                   poseData(1),
                                                                                   poseData(2),
                                                                                   poseData(3),
                                                                                   poseData(4),
                                                                                   poseData(5),
                                                                                   poseData(6)))));
      tagVector.back()->T_w_t_.rot.normalize();
      tagVector.back()->initialized_ = true;
      std::cout << "Initialized tag " << tagId << " to:";
      tagVector.back()->T_w_t_.print();
    }
  }
  std::cout << "Read " << tagVector.size() << " tag poses from the tag map file" << std::endl;
}

//Note that this does not write the gravity vector orientation when OPT_GRAVITY is defined in ImuState.h
void writeTagPoses(const std::string &fname,
                   const std::vector<std::shared_ptr<confusion::Tag>> &tagVector,
                   const std::map<int, int> &tagIdMap) {
  std::ofstream file(fname);

  //Write the tag poses
  for (auto tagIdIter = tagIdMap.begin(); tagIdIter != tagIdMap.end(); ++tagIdIter) {
    file << tagIdIter->first << " " << tagVector[tagIdIter->second]->T_w_t_.trans(0) << " "
         << tagVector[tagIdIter->second]->T_w_t_.trans(1) << " " << tagVector[tagIdIter->second]->T_w_t_.trans(2) << " "
         <<
         tagVector[tagIdIter->second]->T_w_t_.rot.w() << " " << tagVector[tagIdIter->second]->T_w_t_.rot.x() << " "
         << tagVector[tagIdIter->second]->T_w_t_.rot.y() << " " << tagVector[tagIdIter->second]->T_w_t_.rot.z() << "\n";
//		std::cout << "Tag " << tagIdIter->first << std::endl;
//		tagVector[tagIdIter->second]->T_w_t_.print("T_w_t");
  }
  file << "donetags\n";

  file.close();

  std::cout << "Wrote tag map to " << fname << std::endl;
}

#endif /* INCLUDE_CONFUSION_EXAMPLES_SOLVERPARAMETERS_H_ */
