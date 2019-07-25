//
// Created by tim on 10.10.18.
//

// has to go first because of NUM_PROCESS_SENSORS definition
#include "confusion/SensorEnumDefinition.h"

#include "confusion/ImuState.h"
#include "confusion/examples/MultiSensor.h"

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);

  ros::init(argc, argv, "MultiSensor");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");

  confusion::MultiSensor<ImuState> multiSensor(nh, nh_private);

  ros::spin();

  return 0;
}
