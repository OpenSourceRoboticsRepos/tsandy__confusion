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

#ifndef INCLUDE_CONFUSION_EXAMPLES_TAGTRACKER_H_
#define INCLUDE_CONFUSION_EXAMPLES_TAGTRACKER_H_

//#define DEBUG_MEAS_MAN
//#define SYNC_DEBUG
//#define COST_DEBUG

#include <thread>
#include <Eigen/Core>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/info_parser.hpp>
#include <boost/circular_buffer.hpp>
#include <ros/ros.h>
#include <ros/package.h>

#include <std_msgs/Bool.h>
#include <visualization_msgs/MarkerArray.h>
#include <std_msgs/Float64MultiArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <adrl_tag_detector/april_tag_detector.hpp>
#include <adrl_tag_detector/TagArray.h>

#include <confusion/ConFusor.h>
#include <confusion/BatchFusor.h>
#include <confusion/Logger.h>
#include <confusion/utilities/utilities.h>

#include "confusion/models/TagMeas.h"
#include "examples/include/ImuState.h"
#include "examples/include/PammCalibration.h"
#include "examples/include/SolverParameters.h"
#include "confusion/utilities/ros_conversions.h"
#include "confusion/utilities/ImuPropagator.h"
#include "confusion/Diagram.h"


std::string configFile = "/vimhe_config.xml";
double loop_freq = 100; // [Hz]


class TagTracker {
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

	TagTracker(ros::NodeHandle& node);
	~TagTracker();

	void camCalCallback(const sensor_msgs::CameraInfo::ConstPtr& msg);
	void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
	void imuArrayCallback(const std_msgs::Float64MultiArray::ConstPtr& imuMsg);
	void processTagDetections(double t, std::vector<TagDetection>& tagDetections);
	void tagArrayCallback(const adrl_tag_detector::TagArray::ConstPtr& msg);
	void imageCallback(const sensor_msgs::ImageConstPtr& msg);
	void triggerBatchCalCallback(const std_msgs::Bool& msg);
	void runEstimator();
	void stopTracking(const std_msgs::Bool& msg);
	void startTracking(const std_msgs::Bool& msg);
	void stopTracking();
	void startTracking();
    void controlBatchSize();
	void publish(std::shared_ptr<confusion::State> statePtr, const confusion::StateVector* stateVector);

	ros::NodeHandle& node_;
	image_transport::ImageTransport imageTransport_;
	ros::Subscriber subImu_;
	image_transport::Subscriber subImage_;
	ros::Subscriber subTagArray_;
	ros::Subscriber subCameraCalibration_;
	ros::Subscriber subTriggerBatch_;

	image_transport::Publisher imagePub_;
	image_transport::Publisher tagImagePub_;
	ros::Publisher pubState_;
	ros::Publisher pubRtState_;
	ros::Publisher pubStates_;
	ros::Publisher pubTagMarkers_;
	ros::Publisher pubPose_;
	ros::Publisher pubRtPose_;
	ros::Publisher pubTagArray_;

	std::thread estimatorThread_;

	AprilTagDetector tagDetector_;

	confusion::ConFusor conFusor_;
	SolverParameters solverParameters_;

	Eigen::Vector2d gravity_rot_;
	confusion::Pose<double> T_c_i_;
	std::vector<std::shared_ptr<confusion::Tag>> tagVector_;
	std::map<int,int> tagIdMap_; //<tagId,tagVector index>

	bool firstMeasurement_ = true;
	double t_epoch_;
	int batchSize_;
	bool newTagMeasReady_ = false;

//	rosbag::Bag bagOut_;
//	std::string bagOutName_ = "/data/tagTracker.bag";
	bool logData_;

private:
	std::string confusionPath_;

    boost::circular_buffer<ceres::TerminationType> optimization_termination_type;
    unsigned int N_termination_type = 20;
    unsigned int N_early_terminations = 0;
    unsigned int N_successful_terminations = 0;

    std::unique_ptr<confusion::Logger> logger_;

    boost::property_tree::ptree pt;

    //For saving states and running a batch problem at the end
	confusion::StateVector statesBatch_;
	bool runBatch_ = false;
	bool run_ = true;
	bool tracking_ = false;
	bool runEstimatorLoopDone_ = false;

	//For removing intermediate states
    bool dropIntermediateStates_;
    bool simpleDropLogic_;
    int stateSpacing_;
    int numStatesDropped_ = 0;
    double maxStateTimeSpread_;
    double stateThrowoutRotThld_;
    double stateThrowoutTransThld_;
    int stateToDropIndex_ = -1; //-1 means that we shouldn't drop a state

    double t_offset = 1525681287; //Fixed time offset for the leica alignment

    bool forwardPropagateState_ = true;
    confusion::ImuPropagator imuPropagator_;
};


#endif /* INCLUDE_CONFUSION_EXAMPLES_TAGTRACKER_H_ */
