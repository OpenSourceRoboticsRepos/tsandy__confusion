//
// Created by tim on 10.10.18.
//

// has to go first because of NUM_PROCESS_SENSORS definition
#include "confusion/examples/MultiSensorEnumDefinition.h"

#include "confusion/examples/ImuState.h"
#include "confusion/examples/MultiSensor.h"

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);

  ros::init(argc, argv, "MultiSensor");
  ros::NodeHandle nh;

  confusion::MultiSensor<ImuState> multiSensor(nh);

  ros::spin();

  return 0;
}
