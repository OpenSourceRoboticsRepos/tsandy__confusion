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

#ifndef INCLUDE_CONFUSION_EXAMPLES_MULTISENSOR_H_
#define INCLUDE_CONFUSION_EXAMPLES_MULTISENSOR_H_

#define SYNC_DEBUG
//#define COST_DEBUG

#include <ros/package.h>
#include <ros/ros.h>
#include <Eigen/Core>
#include <boost/circular_buffer.hpp>
#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <mutex>
#include <thread>

#include <confusion/OdomWithState.h>
#include <confusion/TagArray.h>
#include <cv_bridge/cv_bridge.h>
#include <eigen_conversions/eigen_msg.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <image_transport/image_transport.h>
#include <maplab_msgs/OdometryWithImuBiases.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64MultiArray.h>
#include <tf/transform_broadcaster.h>
#include <visualization_msgs/MarkerArray.h>

#include <confusion/BatchFusor.h>
#include <confusion/ConFusor.h>
#include <confusion/Logger.h>
#include <confusion/utilities/utilities.h>

#include "confusion/Diagram.h"
#include "confusion/examples/MultiSensorParameters.h"
#include "confusion/models/PoseMeas.h"
#include "confusion/models/TagMeas.h"
#include "confusion/modules/apriltag/AprilTagModule.h"
#include "confusion/utilities/ImuPropagator.h"
#include "confusion/utilities/ros_conversions.h"
#include "confusion/utilities/rotation_utils.h"

namespace confusion {

template <typename StateType>
class MultiSensor {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  MultiSensor(ros::NodeHandle &node);

  ~MultiSensor();

  void imuCallback(const sensor_msgs::Imu::ConstPtr &msg);

  void initializeSensorframeOffset(std::string sensorname);

  template <typename MsgType>
  void externalPoseMeasCallback(const MsgType &msg);

  void externalPoseMeasTFStampedCallback(const geometry_msgs::TransformStampedPtr &msg);

  void externalPoseMeasOdomCallback(const nav_msgs::OdometryPtr &msg);

  void externalPoseMeasOdomWithStateCallback(const OdomWithStatePtr &msg);

  void triggerBatchCalCallback(const std_msgs::Bool &msg);

  virtual void runEstimator();

  void publish(std::shared_ptr<confusion::State> statePtr,
               const confusion::StateVector *stateVector);
  virtual void publishDerived(std::shared_ptr<confusion::State> statePtr,
                              const confusion::StateVector *stateVector) {}

  void stopTracking(const std_msgs::Bool &msg);
  void stopTracking();

  void startTracking(const std_msgs::Bool &msg);
  void startTracking();

  ros::NodeHandle &node_;
  ros::Subscriber subImu_;
  ros::Subscriber subTriggerBatch_;
  std::vector<ros::Subscriber> subsExternalPoseMeas_;

  ros::Publisher pubState_;
  ros::Publisher pubRtState_;
  ros::Publisher pubStates_;
  ros::Publisher pubPose_;
  ros::Publisher pubRtPose_;
  ros::Publisher pubMaplabOdomAndImu_;
  ros::Publisher pubLidarPose_;
  ros::Publisher pubRawImuPose_;
  tf::TransformBroadcaster tfBroadcaster_;

  std::thread estimatorThread_;

  confusion::ConFusor conFusor_;
  MultiSensorParameters multiSensorParameters_;

  Eigen::Vector2d gravity_rot_;

  // Vector of offsets from external reference frames to the estimator world frame
  std::map<std::string, std::shared_ptr<confusion::Pose<double>>> referenceFrameOffsets_;
  // Vector of offsets from the IMU to other sensor frames
  std::map<std::string, std::shared_ptr<confusion::Pose<double>>> sensorFrameOffsets_;
  std::map<std::string, std::shared_ptr<double>> sensorPoseMeasScales_;
  std::map<std::string, std::shared_ptr<confusion::PoseMeasConfig>> sensorPoseMeasConfigs_;

  // Offsets to an external tracking system
  // todo Currently only supports one external tracker and assume there is a
  // prior for this provided in the config. Make this general to support
  // multiple external trackers.
  confusion::Pose<double> T_w_wa_;

  bool firstMeasurement_ = true;
  double t_epoch_;
  int batchSize_;

  bool logData_;

 protected:
  bool forwardPropagateState_;
  bool tracking_ = false;

 private:
  std::string confusionPath_;
  std::unique_ptr<confusion::Logger> logger_;
  boost::property_tree::ptree pt;

  // For saving states and running a batch problem at the end
  confusion::StateVector statesBatch_;
  bool runBatch_ = false;
  bool run_ = true;
  bool runEstimatorLoopDone_ = false;
  int stateToDropIndex_ = -1;  //-1 means that we shouldn't drop a state
  bool newUpdateMeasReady_ = false;

  confusion::ImuPropagator imuPropagator_;
  double t_imu_latest_ = 0.0;

  std::string configFile = "/config/multisensor_config.info";
  double loop_freq = 100;  // [Hz]

  // For publishing estimate information from the callbacks
  std::mutex estimateMutex_;
  confusion::Pose<double> _T_imu_lidar_;
};

}  // namespace confusion

#include "confusion/examples/impl/MultiSensor.h"

#endif /* INCLUDE_CONFUSION_EXAMPLES_MULTISENSOR_H_ */
