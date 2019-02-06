//
// Created by tim on 10.10.18.
//

#include "confusion/examples/ImuState.h"
#include "confusion/examples/MultiSensor.h"
#include "confusion/examples/SensorEnumDefinition.h"

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);

  ros::init(argc, argv, "MultiSensor");
  ros::NodeHandle nh;

  confusion::MultiSensor<ImuState> multiSensor(nh);

  ros::spin();

  return 0;
}
