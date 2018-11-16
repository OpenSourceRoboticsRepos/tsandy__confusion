//
// Created by tim on 10.10.18.
//

#include "confusion/examples/TagTracker.h"

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);

  ros::init(argc, argv, "TagTracker");
  ros::NodeHandle nh;

  confusion::TagTracker tagTracker(nh);

  ros::spin();

  return 0;
}