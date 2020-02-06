//
// Created by tim on 10.10.18.
//

#include "confusion_example/SensorEnumDefinition.h"
#include "confusion_example/ImuState.h"
#include "confusion_example/TagTracker.h"


int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);

//  ros::init(argc, argv, "TagTracker");
//  ros::NodeHandle nh;

  confusion::TagTracker<ImuState> tagTracker("temp.cfg","");
  tagTracker.imuCallback(0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
//  ros::spin();

  return 0;
}
