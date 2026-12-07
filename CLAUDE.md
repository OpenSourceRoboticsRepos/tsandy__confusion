# CLAUDE.md

## What this is
ConFusion (Sandy et al., RA-L 2019, "ConFusion: Sensor Fusion for Complex Robotic Systems Using
Nonlinear Optimization"): a C++ library for moving-horizon estimation (MHE) and batch sensor fusion
on top of Ceres Solver. States, process chains (e.g. IMU preintegration-like chains) and update
measurements are user-defined classes; the `ConFusor` assigns measurements to states, marginalizes
old states into a prior (Schur complement), and optimizes the window; the `BatchFusor` solves the
full problem over all stored states (e.g. for calibration). Ships a visual-inertial AprilTag
tracker example (`example/`) with a 19 s bag (`example/vi_test.bag`).

## Build (ROS 1 catkin; tested upstream with Kinetic/Melodic)
```
cd catkin_ws/src && git clone <this repo> confusion
catkin_make -DCMAKE_BUILD_TYPE=Release -j3 && catkin_make tests -j3
```
Deps: roscpp rosbag roslib std/geometry/sensor_msgs image_transport cv_bridge tf, Eigen3, Ceres,
OpenCV. Without catkin, CMakeLists builds a standalone lib + gtests (needs CMakeLists.txt.in,
which is git-ignored and absent, so use the catkin path).

## Run
- Unit tests: `devel/lib/confusion/{parameterization_test,measurementManagerTest,ImuChainTest,
  ConFusorTest,PriorCostTest,marginalizationTest,distancesTest,rotationUtilsTest,
  static_parameter_random_walk_process_tester}`.
- Example: `rosrun confusion tag_tracker_node` + `rosbag play example/vi_test.bag
  /imu:=/imu0 /camera/camera_info:=/cam0/camera_info`; `rostopic pub -1 /trigger_batch
  std_msgs/Empty` runs the batch problem over all marginalized states (and re-estimates T_c_i).
  Config is read from `<pkg>/example/tagtracker_config.cfg` (boost INFO format, fixed path);
  log written to `<pkg>/data/tagtracker_log.txt` (format: see src/Logger.cpp, matlab/ readers).

## Architecture
- `include/confusion/ConFusor.h`, `src/ConFusor.cpp`: MHE (assignMeasurements, marginalizeFrontStates,
  optimize). `BatchFusor`: full batch. `MeasurementManager`: measurement -> state assignment.
- `PriorConstraint`/`PriorCost`: marginalization prior. `models/`: ImuChain, TagMeas, PoseMeas, ...
- `modules/`: reusable sensor modules (AprilTag, IMU, external reference tracking).
- `example/confusion_example/`: ImuState + TagTracker(Ros) node.

## Gotchas found during replication
- The bag's `/tags` (adrl_tag_detector/TagArray) corners are ordered TL,TR,BL,BR (as msg/TagMsg.msg
  documents), but TagMeas/apriltag_utils expect a cyclic order ((-s,-s),(s,-s),(s,s),(-s,s)).
  Without swapping corners 2 and 3 the estimator diverges.
- The active `T_c_i` in the shipped config is the "250619" rig; the bag is from 2018-02-15 and needs
  the commented "150218" calibration. With the shipped one the estimator also diverges.

## Docker (replication)
`Dockerfile` (osrf/ros:melodic-desktop-full + libceres-dev 1.13, Eigen 3.3.4, OpenCV 3.2).
`docker/run_demo.bash`: gtests, then TagTracker on the bag for MHE windows 5 2 10 20 40, batch
trigger, `docker/analyze.py` evaluation, `[demo] RESULT: PASS|FAIL`. `docker/fix_bag.py` reorders
corners; `docker/make_config.py` picks window size and T_c_i; `docker/patch_timing.py` adds a
`[timing] states=N t_update=...` print to the container copy of TagTrackerRos.h.
```
docker build --progress=plain -t osrr/tsandy__confusion:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=342 -v $PWD/results:/results osrr/tsandy__confusion:demo
```
