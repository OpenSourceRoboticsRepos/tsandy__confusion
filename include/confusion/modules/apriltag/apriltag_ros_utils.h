//
// Created by tim on 17.01.20.
//

#ifndef CONFUSION_ROS_APRILTAG_ROS_UTILS_H
#define CONFUSION_ROS_APRILTAG_ROS_UTILS_H

#include <ros/ros.h>
#include "confusion/modules/apriltag/external/april_tag_detector.hpp"
#include "confusion_ros/TagMsg.h"
#include "confusion_ros/TagArray.h"

TagDetection getTagDetection(const confusion::TagMsg& tagMsg) {
  TagDetection tdOut;
  tdOut.id = (int)(tagMsg.id);
  for (int i=0; i<4; ++i) {
    tdOut.corners[i][0] = tagMsg.corners[i].x;
    tdOut.corners[i][1] = tagMsg.corners[i].y;
  }
}

//Publish a tagArray message from the TagDetections
confusion::TagArray getTagArrayMessage(ros::Time t, std::vector<TagDetection> td) {
	//publish where the corners are and (if cam infos available) and estimation of the tag pose wrt to the cam
	confusion::TagMsg tag;
	confusion::TagArray tags;
	tags.header.stamp = t;

	for (size_t i=0; i<td.size(); ++i) {
		// set the tag id in the message
		tag.id = td[i].id;

		// Fill in the corner points
		for (int j=0; j<4; ++j) {
			tag.corners[j].x = td[i].corners[j][0];
			tag.corners[j].y = td[i].corners[j][1];
			tag.corners[j].z = 0;
		}

//		//calculate pose wrt to camera if available
//		if(cam_info_available) {
//			Eigen::Matrix4d Tmat_c_t = getRelativeTransform(td[i], base_tag_size, cam_info.P[0], cam_info.P[5], cam_info.P[2], cam_info.P[6]);
//
//			Eigen::Matrix<double,3,1> trans = Tmat_c_t.template block<3,1>(0,3) / Tmat_c_t(3,3);
//			Eigen::Matrix<double,3,3> rotMat = Tmat_c_t.block(0,0,3,3);
//			Eigen::Quaternion<double> rot = Eigen::Quaternion<double>(rotMat);
//
//			// copy the translation
//			tag.pose.position.x = trans.x();
//			tag.pose.position.y = trans.y();
//			tag.pose.position.z = trans.z();
//
//			// copy the orientation
//			tag.pose.orientation.x = rot.x();
//			tag.pose.orientation.y = rot.y();
//			tag.pose.orientation.z = rot.z();
//			tag.pose.orientation.w = rot.w();
//		}

		tags.tags.push_back(tag);
	}

	return tags;
}

#endif //CONFUSION_ROS_APRILTAG_ROS_UTILS_H
