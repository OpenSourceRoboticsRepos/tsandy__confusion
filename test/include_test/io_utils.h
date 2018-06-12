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

#ifndef INCLUDE_HYA_EST_IO_UTILS_H_
#define INCLUDE_HYA_EST_IO_UTILS_H_

#include <iostream>
#include <fstream>
#include <vector>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include "confusion/utilities/imu_utils.h"
#include "include_test/TagMeasR.h"
#include "include_test/ImuStateR.h"
//#include "con-fusion/utilities/rosConversions.h"
//#include "ImuMsg.h"
#include <include_test/TagArray.h> //This header file was created for the message defined in adrl_tag_detector copied into confusion to avoid the dependency
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Imu.h>


//todo Deque or vector for measurements?
//This imports imu, tag and igps data from one data file. Used on the 230617 datasets.
bool importDataFromBag(std::string bag_in,
		std::deque<std::shared_ptr<ImuMeasC>>& imuMeasVec, std::vector<std::shared_ptr<TagMeasR>>& tagMeasVec,
		const ImuCalibration& imuCalibration, const TagMeasCalibration& tagMeasCalibration,
		Eigen::Vector2d& gravity_rot, Eigen::Matrix<double,3,4>& projMat,
		confusion::Pose<double>& T_c_i) {
	//Open the bag file
	rosbag::Bag bag(bag_in);

	//First check if there is a camera_info message to pull in the camera calibration
	std::vector<std::string> caminfo_topic_vec;
	caminfo_topic_vec.push_back("/camera/camera_info");
	caminfo_topic_vec.push_back("camera/camera_info");
	rosbag::View caminfo_view(bag, rosbag::TopicQuery(caminfo_topic_vec));
	for (rosbag::MessageInstance const m: caminfo_view) {
		sensor_msgs::CameraInfo::ConstPtr camInfoMsg = m.instantiate<sensor_msgs::CameraInfo>();

		if (camInfoMsg != NULL) {
			projMat.setZero();
			projMat(0,0) = camInfoMsg->P[0];
			projMat(0,2) = camInfoMsg->P[2];
			projMat(1,1) = camInfoMsg->P[5];
			projMat(1,2) = camInfoMsg->P[6];
			projMat(2,3) = 1.0;

			std::cout << "projMat set while importing data:\n" << projMat << std::endl;
			break;
		}
	}

	//Import all measurements
	std::vector<std::string> imu_topic_vec;
	imu_topic_vec.push_back("/imu");
	imu_topic_vec.push_back("/tags");
	imu_topic_vec.push_back("imu");
	imu_topic_vec.push_back("tags");

	rosbag::View imu_view(bag, rosbag::TopicQuery(imu_topic_vec));

	int count = 0;
	for (rosbag::MessageInstance const m: imu_view) {
//		hya_est::ImuMsg::ConstPtr imuMsg = m.instantiate<hya_est::ImuMsg>();
//
//		if (imuMsg != NULL) {
//			//Read IMU message and add it to the queue.
//			double t_imu_source = imuMsg->header.stamp.toSec();
//
//			Eigen::Vector3d a(imuMsg->linear_acceleration.x,
//							  imuMsg->linear_acceleration.y,
//							  imuMsg->linear_acceleration.z);
//			Eigen::Vector3d w(imuMsg->angular_velocity.x,
//							  imuMsg->angular_velocity.y,
//							  imuMsg->angular_velocity.z);
//
//			ImuMeasC meas(t_imu_source, imuMsg->seq, a, w, imuMsg->syncOutFlag);
//			imuMeasVec.push_back(meas);
//
//			continue;
//		}

		sensor_msgs::Imu::ConstPtr imuMsg2 = m.instantiate<sensor_msgs::Imu>();

		if (imuMsg2 != NULL) {
			//Read IMU message and add it to the queue.
			double t_imu_source = imuMsg2->header.stamp.toSec();

			Eigen::Vector3d a(imuMsg2->linear_acceleration.x,
							  imuMsg2->linear_acceleration.y,
							  imuMsg2->linear_acceleration.z);
			Eigen::Vector3d w(imuMsg2->angular_velocity.x,
							  imuMsg2->angular_velocity.y,
							  imuMsg2->angular_velocity.z);

//			ImuMeasC meas(t_imu_source, a, w, imuCalibration, gravity_rot, 0);
			imuMeasVec.push_back(std::make_shared<ImuMeasC>(t_imu_source, a, w, imuCalibration, gravity_rot, IMU));

			continue;
		}

		adrl_tag_detector::TagArray::ConstPtr tagMsg = m.instantiate<adrl_tag_detector::TagArray>();

		if (tagMsg != NULL) {
			//Add the pose measurements to the filter
			for (int i=0; i<(tagMsg->tags).size(); ++i) {
//				ct::sensorfusion::Pose<double> T_c_t(tagMsg->tags[i].pose.position.x, tagMsg->tags[i].pose.position.y, tagMsg->tags[i].pose.position.z,
//						tagMsg->tags[i].pose.orientation.w, tagMsg->tags[i].pose.orientation.x,
//						tagMsg->tags[i].pose.orientation.y, tagMsg->tags[i].pose.orientation.z);

				TagDetection td;
				td.id = tagMsg->tags[i].id;
				td.image_seq = tagMsg->header.seq;

				td.corners[3][0] = tagMsg->tags[i].corners[0].x;
				td.corners[3][1] = tagMsg->tags[i].corners[0].y;
				td.corners[2][0] = tagMsg->tags[i].corners[1].x;
				td.corners[2][1] = tagMsg->tags[i].corners[1].y;
				td.corners[0][0] = tagMsg->tags[i].corners[2].x;
				td.corners[0][1] = tagMsg->tags[i].corners[2].y;
				td.corners[1][0] = tagMsg->tags[i].corners[3].x;
				td.corners[1][1] = tagMsg->tags[i].corners[3].y;

//				TagMeasR tagMeas(tagMsg->header.stamp.toSec(), td, T_c_i, tagMeasCalibration, 0);
				tagMeasVec.push_back(std::make_shared<TagMeasR>(tagMsg->header.stamp.toSec(), td, T_c_i, tagMeasCalibration, TAG));
			}

			continue;
		}
	}

	if (!imuMeasVec.empty())
		std::cout << "Imported " << imuMeasVec.size() << " imu measurements between " <<
				imuMeasVec.front()->t_-imuMeasVec.front()->t_ << " and " << imuMeasVec.back()->t_-imuMeasVec.front()->t_ << std::endl;
	else
		std::cout << "No imu measurements found???" << std::endl;

	if (!tagMeasVec.empty())
		std::cout << "Imported " << tagMeasVec.size() << " pose measurements between " <<
				tagMeasVec.front()->t_-imuMeasVec.front()->t_ << " and " << tagMeasVec.back()->t_-imuMeasVec.front()->t_ << std::endl;
	else
		std::cout << "No pose measurements found???" << std::endl;

	return true;
}

#endif /* INCLUDE_HYA_EST_IO_UTILS_H_ */
