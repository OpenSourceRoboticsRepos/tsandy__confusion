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

//#include "confusion/examples/MultiSensor.h"

namespace confusion {

template <typename StateType>
MultiSensor<StateType>::MultiSensor(ros::NodeHandle &node)
    : node_(node),
      conFusor_(std::make_shared<StateType>(referenceFrameOffsets_)),
      statesBatch_(NUM_PROCESS_SENSORS, NUM_UPDATE_SENSORS),
      imuPropagator_(5000) {
  confusionPath_ = ros::package::getPath("confusion");
  configFile = confusionPath_ + configFile;
  std::string logFileName = confusionPath_ + "/data/tagtracker_log.txt";
  logger_ = std::unique_ptr<confusion::Logger>(
      new confusion::Logger(logFileName, *conFusor_.stateVector_.front()));

  boost::property_tree::read_info(configFile, pt);

  logData_ = pt.get<bool>("logData");

  conFusor_.setSolverOptions(pt.get<int>("numThreads"), pt.get<int>("maxNumIterations"));
  batchSize_ = pt.get<int>("batchSize");
  runBatch_ = pt.get<bool>("runBatch");
  forwardPropagateState_ = pt.get<bool>("forwardPropagateState");

  multiSensorParameters_.twi_init_stddev = pt.get<double>("twi_init_stddev");
  multiSensorParameters_.qwi_init_stddev = pt.get<double>("qwi_init_stddev");
  multiSensorParameters_.vwi_init_stddev = pt.get<double>("vwi_init_stddev");
  multiSensorParameters_.ba_init_stddev = pt.get<double>("ba_init_stddev");
  multiSensorParameters_.bg_init_stddev = pt.get<double>("bg_init_stddev");

  // Set the initial constraint on the state
  std::vector<Eigen::MatrixXd> stateParamInitialWeightings(
      conFusor_.stateVector_.front()->parameters_.size());
  Eigen::MatrixXd param_weighting(3, 3);
  param_weighting.setIdentity();
  param_weighting /= multiSensorParameters_.twi_init_stddev;
  stateParamInitialWeightings[0] = param_weighting;

  param_weighting.setIdentity();
  param_weighting /= multiSensorParameters_.qwi_init_stddev;
  stateParamInitialWeightings[1] = param_weighting;

  param_weighting.setIdentity();
  param_weighting /= multiSensorParameters_.vwi_init_stddev;
  stateParamInitialWeightings[2] = param_weighting;

  param_weighting.setIdentity();
  param_weighting /= multiSensorParameters_.ba_init_stddev;
  stateParamInitialWeightings[3] = param_weighting;

  param_weighting.setIdentity();
  param_weighting /= multiSensorParameters_.bg_init_stddev;
  stateParamInitialWeightings[4] = param_weighting;

  conFusor_.stateVector_.front()->setInitialStateWeighting(stateParamInitialWeightings);

  multiSensorParameters_.imuCalibration_.gravityMagnitude_ = pt.get<double>("gravityMagnitude");
  multiSensorParameters_.wi_stddev_ = pt.get<double>("wi_stddev");
  multiSensorParameters_.ai_stddev_ = pt.get<double>("ai_stddev");
  multiSensorParameters_.bg_stddev_ = pt.get<double>("bg_stddev");
  multiSensorParameters_.ba_stddev_ = pt.get<double>("ba_stddev");
  multiSensorParameters_.initialize();

  gravity_rot_.setZero();
#ifdef OPT_GRAVITY
  //	Eigen::MatrixXd gravityRotInitialWeighting(2,2);
  //	gravityRotInitialWeighting.setIdentity();
  //	gravityRotInitialWeighting /=
  // tagTrackerParameters_.tagMeasCalibration_.ftr_init_stddev;
  conFusor_.addStaticParameter(
      confusion::Parameter(gravity_rot_.data(), 2, "g_r"));  //, gravityRotInitialWeighting);
#endif

  // Initialize external posemeas sources and subscribers.
  for (auto &child : pt.get_child("external_pose_meas")) {
    std::string sensor_name = child.first.data();
    initializeSensorframeOffset(sensor_name);

    // Check for msg types and initialize subscribers.
    std::string msg_type = child.second.get<std::string>("msg_type");
    if (msg_type == "geometry_msgs::TransformStamped") {
      subsExternalPoseMeas_.push_back(
          node_.subscribe(child.second.get<std::string>("ros_topic"), 10,
                          &MultiSensor<StateType>::externalPoseMeasTFStampedCallback, this,
                          ros::TransportHints().tcpNoDelay()));
    } else if (msg_type == "nav_msgs::Odometry") {
      subsExternalPoseMeas_.push_back(
          node_.subscribe(child.second.get<std::string>("ros_topic"), 10,
                          &MultiSensor<StateType>::externalPoseMeasOdomCallback, this,
                          ros::TransportHints().tcpNoDelay()));
    } else if (msg_type == "OdomWithState") {
      subsExternalPoseMeas_.push_back(
          node_.subscribe(child.second.get<std::string>("ros_topic"), 10,
                          &MultiSensor<StateType>::externalPoseMeasOdomWithStateCallback, this,
                          ros::TransportHints().tcpNoDelay()));
    } else {
      std::cerr << " unknown message type: " << msg_type;
    }
  }

  // TODO (Hermann) Do we need this callback with external measurements?
  // TODO (Hermann) Why does this take a bool previous newTagMeasReady_?
  // TODO (Tim) If I understand correctly, this halts the solver once new measurements come in.
  //            What exactly is the problem?
  auto callbackPtr = std::make_shared<confusion::SolverOverrunCallback>(newUpdateMeasReady_);
  conFusor_.setIterationCallback(callbackPtr);

  // Set up publishers and subscribers
  pubStates_ = node_.advertise<geometry_msgs::PoseArray>("/states", 10);
  pubState_ = node_.advertise<std_msgs::Float64MultiArray>("/pose_est_out", 10);
  pubRtState_ = node_.advertise<std_msgs::Float64MultiArray>("/rt_est_out", 10);
  pubPose_ = node_.advertise<geometry_msgs::PoseStamped>("/T_w_ie", 10);
  pubRtPose_ = node_.advertise<geometry_msgs::PoseStamped>("/T_w_ie_rt", 10);
  pubMaplabOdomAndImu_ =
      node_.advertise<maplab_msgs::OdometryWithImuBiases>("/maplab_odometry_input", 10);

      // TODO Temp for debugging
      pubLidarPose_ = node_.advertise<geometry_msgs::PoseStamped>("/lidarPoseRaw", 10);
  pubRawImuPose_ = node_.advertise<geometry_msgs::PoseStamped>("/imuPoseRaw", 10);

  subTriggerBatch_ =
      node_.subscribe("/trigger_batch", 1, &MultiSensor<StateType>::triggerBatchCalCallback, this);

  // Start listening for measurements
  subImu_ =
      node_.subscribe(pt.get<std::string>("imu_topic"), 1000, &MultiSensor<StateType>::imuCallback,
                      this, ros::TransportHints().tcpNoDelay());

  // Start the estimator
  estimatorThread_ = std::thread(&MultiSensor<StateType>::runEstimator, this);
  estimatorThread_.detach();

  std::cout << "[MultiSensor] Initialization complete." << std::endl;
}

template <typename StateType>
MultiSensor<StateType>::~MultiSensor() {}

template <typename StateType>
void MultiSensor<StateType>::initializeSensorframeOffset(std::string sensor_name) {
  // get the configuration subtree of this sensorframe
  boost::property_tree::ptree config = pt.get_child("external_pose_meas." + sensor_name);
  std::string frame = config.get<std::string>("frame");

  // create pose for initial offset. The user can specify T_imu_sensor or T_sensor_imu
  auto T_imu_sensor = std::make_shared<confusion::Pose<double>>();
  std::string settings_key = "T_imu_" + frame;
  boost::optional<double> tx_imu_sensor = config.get_optional<double>(settings_key + ".px");
  if (tx_imu_sensor) {
    std::cout << "Found " << settings_key << std::endl;
    T_imu_sensor->trans(0) = config.get<double>(settings_key + ".px");
    T_imu_sensor->trans(1) = config.get<double>(settings_key + ".py");
    T_imu_sensor->trans(2) = config.get<double>(settings_key + ".pz");
    T_imu_sensor->rot.w() = config.get<double>(settings_key + ".qw");
    T_imu_sensor->rot.x() = config.get<double>(settings_key + ".qx");
    T_imu_sensor->rot.y() = config.get<double>(settings_key + ".qy");
    T_imu_sensor->rot.z() = config.get<double>(settings_key + ".qz");
    T_imu_sensor->rot.normalize();
  } else {
    std::string settings_key_inv = "T_" + frame + "_imu";
    boost::optional<double> tx_sensor_imu = config.get_optional<double>(settings_key_inv + ".px");
    if (tx_sensor_imu) {
      std::cout << "Found " << settings_key_inv << std::endl;
      confusion::Pose<double> T_sensor_imu;
      T_sensor_imu.trans(0) = config.get<double>(settings_key_inv + ".px");
      T_sensor_imu.trans(1) = config.get<double>(settings_key_inv + ".py");
      T_sensor_imu.trans(2) = config.get<double>(settings_key_inv + ".pz");
      T_sensor_imu.rot.w() = config.get<double>(settings_key_inv + ".qw");
      T_sensor_imu.rot.x() = config.get<double>(settings_key_inv + ".qx");
      T_sensor_imu.rot.y() = config.get<double>(settings_key_inv + ".qy");
      T_sensor_imu.rot.z() = config.get<double>(settings_key_inv + ".qz");
      T_sensor_imu.rot.normalize();

      *T_imu_sensor = T_sensor_imu.inverse();
    } else {
      std::cout << "ERROR: Neither " << settings_key << " nor " << settings_key_inv
                << " are specified in the config file for sensor " << frame << std::endl;
      abort();
    }
  }
  T_imu_sensor->print(settings_key);
  sensorFrameOffsets_[frame] = T_imu_sensor;

  // scale defaults to 1
  auto scale = std::make_shared<double>(config.get<double>("scale", 1.0));
  sensorPoseMeasScales_[frame] = scale;

  auto pose_meas_config = std::make_shared<confusion::PoseMeasConfig>();
  pose_meas_config->w_trans = 1.0 / config.get<double>("pose_meas_trans_stddev");
  pose_meas_config->w_rot = 1.0 / config.get<double>("pose_meas_rot_stddev");
  pose_meas_config->sensorOffset_trans_init_stddev = config.get<double>("t_init_stddev");
  pose_meas_config->sensorOffset_rot_init_stddev = config.get<double>("q_init_stddev");
  pose_meas_config->useLossFunction = config.get<bool>("use_loss_function");
  pose_meas_config->lossCoefficient = config.get<double>("loss_coefficient");
  sensorPoseMeasConfigs_[frame] = pose_meas_config;

  // Optimisation of Translation
  if (config.get<bool>("optimize_t_imu")) {
    Eigen::MatrixXd t_imu_sensor_initial_weighting(3, 3);
    t_imu_sensor_initial_weighting.setIdentity();
    t_imu_sensor_initial_weighting /= pose_meas_config->sensorOffset_trans_init_stddev;
    confusion::Parameter tParam(T_imu_sensor->trans.data(), 3, "t_imu_" + frame);
    tParam.setInitialConstraintWeighting(t_imu_sensor_initial_weighting);
    conFusor_.addStaticParameter(tParam);
  } else {
    conFusor_.addStaticParameter(
        confusion::Parameter(T_imu_sensor->trans.data(), 3, "t_imu_" + frame, true));
  }

  // Optimisation of Rotation
  if (config.get<bool>("optimize_q_imu")) {
    Eigen::MatrixXd q_imu_sensor_initial_weighting(3, 3);
    q_imu_sensor_initial_weighting.setIdentity();
    q_imu_sensor_initial_weighting /= pose_meas_config->sensorOffset_rot_init_stddev;

    confusion::Parameter tParam(T_imu_sensor->rot.coeffs().data(), 4, "q_imu_" + frame, false,
                                std::make_shared<confusion::QuatParam>());
    tParam.setInitialConstraintWeighting(q_imu_sensor_initial_weighting);
    conFusor_.addStaticParameter(tParam);
  } else {
    conFusor_.addStaticParameter(confusion::Parameter(T_imu_sensor->rot.coeffs().data(), 4,
                                                      "q_imu_" + frame, true,
                                                      std::make_shared<confusion::QuatParam>()));
  }

  // Optimisation of Scale
  if (config.get<bool>("optimize_scale", false)) {
    conFusor_.addStaticParameter(
        confusion::Parameter(scale.get(), 1, "scale_" + sensor_name, false));
  } else {
    conFusor_.addStaticParameter(
        confusion::Parameter(scale.get(), 1, "scale_" + sensor_name, true));
  }
};

template <typename StateType>
void MultiSensor<StateType>::imuCallback(const sensor_msgs::Imu::ConstPtr &imuMsg) {
  if (!run_) return;

  if (firstMeasurement_) {
    t_epoch_ = imuMsg->header.stamp.toSec();
    firstMeasurement_ = false;
  }

  double t_imu_source = imuMsg->header.stamp.toSec() - t_epoch_;
  t_imu_latest_ = t_imu_source;

  Eigen::Vector3d a(imuMsg->linear_acceleration.x, imuMsg->linear_acceleration.y,
                    imuMsg->linear_acceleration.z);
  Eigen::Vector3d w(imuMsg->angular_velocity.x, imuMsg->angular_velocity.y,
                    imuMsg->angular_velocity.z);

  conFusor_.addProcessMeasurement(std::make_shared<confusion::ImuMeas>(
      t_imu_source, a, w, &multiSensorParameters_.imuCalibration_, &gravity_rot_));

  // Optionally publish the forward-propagated state at IMU rate
  if (forwardPropagateState_) {
    confusion::ImuMeas meas(t_imu_source, a, w, &multiSensorParameters_.imuCalibration_,
                            &gravity_rot_);
    imuPropagator_.addImuMeasurement(meas);

    if (tracking_) {
      confusion::ImuStateParameters state = imuPropagator_.propagate(t_imu_source);

      geometry_msgs::PoseStamped pose_msg = getMsg(state.T_w_i_, "/world", ros::Time(state.t()));
      pubRtPose_.publish(pose_msg);

      std_msgs::Float64MultiArray msg;
      msg.layout.dim.resize(1);
      msg.layout.dim[0].label = "state";
      msg.layout.dim[0].size = 1;
      msg.layout.dim[0].stride = 21;
      msg.data.resize(21);
      msg.data[0] = state.t_ + t_epoch_;
      msg.data[1] = 0;  // State index no longer used??
      msg.data[2] = state.T_w_i_.trans.x();
      msg.data[3] = state.T_w_i_.trans.y();
      msg.data[4] = state.T_w_i_.trans.z();
      msg.data[5] = state.T_w_i_.rot.w();
      msg.data[6] = state.T_w_i_.rot.x();
      msg.data[7] = state.T_w_i_.rot.y();
      msg.data[8] = state.T_w_i_.rot.z();
      msg.data[9] = state.angVel_.x();
      msg.data[10] = state.angVel_.y();
      msg.data[11] = state.angVel_.z();
      msg.data[12] = state.linVel_.x();
      msg.data[13] = state.linVel_.y();
      msg.data[14] = state.linVel_.z();
      msg.data[15] = state.accelBias_.x();
      msg.data[16] = state.accelBias_.y();
      msg.data[17] = state.accelBias_.z();
      msg.data[18] = state.gyroBias_.x();
      msg.data[19] = state.gyroBias_.y();
      msg.data[20] = state.gyroBias_.z();
      pubRtState_.publish(msg);

      // Publish tf message
      tfBroadcaster_.sendTransform(
          tf::StampedTransform(getTfMsg(state.T_w_i_), ros::Time::now(), "world", "imu"));
    }
  }

  // Publish tfs here to keep them up to date
  // todo Is this really needed?
  confusion::Pose<double> T_imu_lidar;
  {
    std::lock_guard<std::mutex> lg(estimateMutex_);
    T_imu_lidar = _T_imu_lidar_;
  }

  std::string lidar_frame = pt.get_child("external_pose_meas.lidar").get<std::string>("frame");

  tfBroadcaster_.sendTransform(
      tf::StampedTransform(getTfMsg(T_imu_lidar), ros::Time::now(), "imu", lidar_frame));

#ifdef SYNC_DEBUG
// std::cout << "Imu meas received with stamp " << t_imu_source << std::endl;
#endif
}

template <typename StateType>
void MultiSensor<StateType>::externalPoseMeasTFStampedCallback(
    const geometry_msgs::TransformStampedPtr &msg) {
  externalPoseMeasCallback(msg);
}

template <typename StateType>
void MultiSensor<StateType>::externalPoseMeasOdomCallback(const nav_msgs::OdometryPtr &msg) {
  externalPoseMeasCallback(msg);
}

template <typename StateType>
void MultiSensor<StateType>::externalPoseMeasOdomWithStateCallback(const OdomWithStatePtr &msg) {
  externalPoseMeasCallback(msg);
}

template <typename StateType>
template <typename MsgType>
void MultiSensor<StateType>::externalPoseMeasCallback(const MsgType &msg) {
  if (firstMeasurement_) {
    t_epoch_ = msg->header.stamp.toSec();
    firstMeasurement_ = false;
  }

  double t = msg->header.stamp.toSec() - t_epoch_;

  // Get the sensor configuration
  std::shared_ptr<confusion::Pose<double>> sensorOffsetPtr;
  std::shared_ptr<confusion::PoseMeasConfig> poseMeasConfigPtr;
  std::shared_ptr<double> scalePtr;
  try {
    sensorOffsetPtr = sensorFrameOffsets_.at(msg->child_frame_id);
    poseMeasConfigPtr = sensorPoseMeasConfigs_.at(msg->child_frame_id);
    scalePtr = sensorPoseMeasScales_.at(msg->child_frame_id);
  } catch (...) {
    std::cerr << "ERROR: PoseMeas received message with uninitialized child_frame_id '"
              << msg->child_frame_id << "'. Throwing out the measurement." << std::endl;
    return;
  }

  confusion::Pose<double> T_wa_ba_meas = confusion::getPoseFromMsg(msg);

  conFusor_.addUpdateMeasurement(
      std::make_shared<confusion::PoseMeas>(t, msg->header.frame_id, *sensorOffsetPtr, T_wa_ba_meas,
                                            *poseMeasConfigPtr, scalePtr.get(), POSEMEAS));
  newUpdateMeasReady_ = true;

  // todo Temp for debugging
  pubLidarPose_.publish(getMsg(T_wa_ba_meas, "/world"));

#ifdef SYNC_DEBUG
  std::cout << "PoesMeas received with stamp " << t << " from frame " << msg->header.frame_id
            << " to frame " << msg->child_frame_id << ". delayed vs IMU measurements by "
            << t_imu_latest_ - t << " sec" << std::endl;
#endif
}

template <typename StateType>
void MultiSensor<StateType>::runEstimator() {
  ros::Rate loop_rate(loop_freq);

  while (run_) {
    if (!ros::ok()) {
      run_ = false;
      tracking_ = false;
      break;
    }

    ros::Time t_start = ros::Time::now();

    if (!conFusor_.assignMeasurements()) {
      loop_rate.sleep();
      continue;  // No new states or measurements added, so wait for more
                 // measurements
    }
    newUpdateMeasReady_ = false;

    if (conFusor_.numStates() > batchSize_) {
      if (conFusor_.numStates() - batchSize_ > 1)
        std::cout << "WARNING: Had to marginalize " << conFusor_.numStates() - batchSize_
                  << " states in one iteration. The estimator is not running "
                     "fast enough."
                  << std::endl;
      //      std::cout << "marginalizing " << conFusor_.numStates() -
      //      batchSize_ << " of " << conFusor_.numStates()
      //                << " states. t_state_front=" <<
      //                conFusor_.stateVector_.front()->t_ << std::endl;

      stateToDropIndex_ -= conFusor_.numStates() - batchSize_;

      // Optionally store the marginalized states to run a batch prboblem later
      if (runBatch_)
        conFusor_.marginalizeFrontStates(conFusor_.numStates() - batchSize_, &statesBatch_);
      else
        conFusor_.marginalizeFrontStates(conFusor_.numStates() - batchSize_);
    }

    // Remove the desired intermediate state
    // This is done here because the last Ceres problem has to be preserved
    // until after marginalization
    if (stateToDropIndex_ > 0) {
      conFusor_.removeIntermediateState(stateToDropIndex_);
    }

    conFusor_.optimize();
    conFusor_.briefPrint();

    // confusion::Pose<double> T_w_lidar;
    // try {
    //  T_w_lidar = *referenceFrameOffsets_.at("/map");
    //  T_w_lidar.print("T_w_lidar");
    //}
    // catch (const std::out_of_range &oor) {}
    // auto &T_imu_lidar_ptr = sensorFrameOffsets_["lidar"];
    // T_imu_lidar_ptr->print("T_imu_lidar");

    tracking_ = true;

//		ros::Time t_beforeDiagram = ros::Time::now();
//		confusion::Diagram diagram(conFusor_);
//		std::cout << "Drawing diagram took " << (ros::Time::now() -
// t_beforeDiagram).toSec() << " seconds\n";

//		controlBatchSize();

//		T_c_i_.print("T_c_i");
#ifdef OPT_GRAVITY
    std::cout << "gravity_rot: " << gravity_rot_.transpose() << std::endl;
#endif

    ros::Time t_end = ros::Time::now();
    double t_iter = (t_end - t_start).toSec();

    // std::cout << "Estimate delayed from latest IMU measurement by " <<
    // t_imu_latest_-conFusor_.stateVector_.back()->t() << " sec. Solver time: "
    // << t_iter << " sec" << std::endl;
    std::cout << "MultiSensor run took " << t_iter << " sec\n" << std::endl;

    if (t_iter > 0.15)
      std::cout << "Long estimator iteration. It took " << t_iter << " sec" << std::endl;

    publish(conFusor_.stateVector_.back(), &(conFusor_.stateVector_));

    if (logData_) {
      Eigen::VectorXd priorResidual;
      std::vector<Eigen::VectorXd> processResiduals;
      std::vector<Eigen::VectorXd> updateResiduals;
      conFusor_.getResiduals(priorResidual, processResiduals, updateResiduals);

      logger_->writeBatch(conFusor_.stateVector_);
      logger_->writeStaticParameters(conFusor_.staticParameters_,
                                     conFusor_.stateVector_.back()->t_);
      logger_->writeResiduals(priorResidual, processResiduals, updateResiduals);

      // Print the residuals
      // std::cout << "Prior residual: " << priorResidual.transpose() << "\n";
      // for (auto &res: processResiduals)
      //  std::cout << "Process residual: " << res.transpose() << "\n";
      // for (auto &res: updateResiduals)
      //  std::cout << "Update residual: " << res.transpose() << "\n";
      // std::cout << std::endl;

      // todo Temp Additionally log the lidar update
      if (!conFusor_.stateVector_.back()->updateMeasurements_[POSEMEAS].empty()) {
        auto lidarMeas = std::dynamic_pointer_cast<PoseMeas>(
            conFusor_.stateVector_.back()->updateMeasurements_[POSEMEAS].front());

        if (lidarMeas) {
          confusion::Pose<double> T_w_i_meas = lidarMeas->getMeasuredImuPose();
          Eigen::VectorXd lidarMeasData(8);
          lidarMeasData << lidarMeas->t(), T_w_i_meas.trans(0), T_w_i_meas.trans(1),
              T_w_i_meas.trans(2), T_w_i_meas.rot.x(), T_w_i_meas.rot.y(), T_w_i_meas.rot.z(),
              T_w_i_meas.rot.w();
          logger_->writeUserDataVector(lidarMeasData);
        }
      }
    }

    loop_rate.sleep();
  }

  runEstimatorLoopDone_ = true;
}

template <typename StateType>
void MultiSensor<StateType>::stopTracking() {
  std::cout << "Stopping tracking" << std::endl;

  // Stop the estimator and wait for it to exit
  run_ = false;
  tracking_ = false;
  while (ros::ok() && !runEstimatorLoopDone_) ros::Rate(10).sleep();

  // Stop tracking so that it can be started with the optimized parameters
  conFusor_.stopTracking(&statesBatch_);

  runEstimatorLoopDone_ = false;
}

template <typename StateType>
void MultiSensor<StateType>::startTracking() {
  if (run_) {
    std::cout << "MultiSensor is already running." << std::endl;
    return;
  }

  stateToDropIndex_ = -1;  // Careful. This holds some internal memory and needs to be reset.

  std::cout << "Starting tracking" << std::endl;
  run_ = true;
  estimatorThread_ = std::thread(&MultiSensor<StateType>::runEstimator, this);
  estimatorThread_.detach();
}

template <typename StateType>
void MultiSensor<StateType>::stopTracking(const std_msgs::Bool &msg) {
  stopTracking();
}

template <typename StateType>
void MultiSensor<StateType>::startTracking(const std_msgs::Bool &msg) {
  startTracking();
}

template <typename StateType>
void MultiSensor<StateType>::triggerBatchCalCallback(const std_msgs::Bool &msg) {
  if (!runBatch_) {
    std::cout << "WARNING: User requested a batch calibration run even "
                 "runBatch is not set in "
                 "the config file. Cannot perform the batch calibration."
              << std::endl;
    return;
  }

  if (run_) stopTracking();

  std::cout << "Starting a batch calibration run for " << statesBatch_.size() << " states"
            << std::endl;

  // Activate the extrinsic calibrations
  auto &T_c_i_ptr = sensorFrameOffsets_["cam"];
  conFusor_.staticParameters_.getParameter(T_c_i_ptr->trans.data())->unsetConstant();
  conFusor_.staticParameters_.getParameter(T_c_i_ptr->rot.coeffs().data())->unsetConstant();

  // todo TEMP Don't use either IMU for the batch problem
  //	for (int i=0; i<statesBatch_.size(); ++i) {
  ////		auto statePtr =
  /// std::dynamic_pointer_cast<ImuState>(statesBatch_[i]);
  //		statesBatch_[i]->processChains_[IMU_E]->initialized_ = false;
  //		statesBatch_[i]->processChains_[IMU_B]->initialized_ = false;
  //	}

  // todo Be careful! I don't want to send this to SL! Separate the publishing
  // functions?
  publish(statesBatch_.back(), &statesBatch_);

  confusion::BatchFusor batchFusor(statesBatch_, conFusor_.staticParameters_);
  batchFusor.buildProblem();

  Eigen::VectorXd priorResidual;
  priorResidual.resize(0);
  std::vector<Eigen::VectorXd> processResiduals;
  std::vector<Eigen::VectorXd> updateResiduals;
  batchFusor.getResiduals(processResiduals, updateResiduals);

  batchFusor.optimize();

  batchFusor.printParameterCovariance(T_c_i_ptr->trans.data(), "t_c_i");
  batchFusor.printParameterCovariance(T_c_i_ptr->rot.coeffs().data(), "q_c_i");

  // todo Be careful! I don't want to send this to SL! Separate the publishing
  // functions?
  publish(statesBatch_.back(), &statesBatch_);

  T_c_i_ptr->print("T_c_i");
  // conFusor_.stateVector_.front()->print();

  processResiduals.clear();
  updateResiduals.clear();
  batchFusor.getResiduals(processResiduals, updateResiduals);

  if (logData_) {
    logger_->writeBatch(batchFusor.stateVector_);
    logger_->writeStaticParameters(conFusor_.staticParameters_, statesBatch_.back()->t_);
    logger_->writeResiduals(priorResidual, processResiduals, updateResiduals);
  }

  // todo Calibration file for VI?
  //	writePammCalibration(tagVector_, tagIdMap_, T_b_ib_, T_ie_e_, b_q_,
  // gravity_rot_);

  // Reset the status of the extrinsic calibration parameters
  if (!pt.get<bool>("optimizeTci")) {
    conFusor_.staticParameters_.getParameter(T_c_i_ptr->trans.data())->setConstant();
    conFusor_.staticParameters_.getParameter(T_c_i_ptr->rot.coeffs().data())->setConstant();
  }

  // Empty the batch states to start logging for another batch problem
  statesBatch_.reset();

  // Now restart the estimator
  startTracking();
}

template <typename StateType>
void MultiSensor<StateType>::publish(std::shared_ptr<confusion::State> statePtr,
                                     const confusion::StateVector *stateVector) {
  // Publish the most recent state for use in SL
  // state is assumed to be an IMUState, otherwise this whole function does not
  // work
  auto state = std::dynamic_pointer_cast<StateType>(statePtr);

  if (forwardPropagateState_) {
    imuPropagator_.update(state->getParameterStruct());
  }

  // todo Remove the unused entries from this message
  std_msgs::Float64MultiArray msg;
  msg.layout.dim.resize(1);
  msg.layout.dim[0].label = "state";
  msg.layout.dim[0].size = 1;
  msg.layout.dim[0].stride = 17;
  msg.data.resize(17);
  msg.data[0] = state->t_ + t_epoch_;
  msg.data[1] = state->T_w_i_.trans.x();
  msg.data[2] = state->T_w_i_.trans.y();
  msg.data[3] = state->T_w_i_.trans.z();
  msg.data[4] = state->T_w_i_.rot.w();
  msg.data[5] = state->T_w_i_.rot.x();
  msg.data[6] = state->T_w_i_.rot.y();
  msg.data[7] = state->T_w_i_.rot.z();
  msg.data[8] = state->linVel_.x();
  msg.data[9] = state->linVel_.y();
  msg.data[10] = state->linVel_.z();
  msg.data[11] = state->accelBias_.x();
  msg.data[12] = state->accelBias_.y();
  msg.data[13] = state->accelBias_.z();
  msg.data[14] = state->gyroBias_.x();
  msg.data[15] = state->gyroBias_.y();
  msg.data[16] = state->gyroBias_.z();
  pubState_.publish(msg);

  // publish Odometry, Covariance and IMU Biases in Maplab Format
  maplab_msgs::OdometryWithImuBiases ml_msg;
  ml_msg.header.stamp = ros::Time(state->t());
  ml_msg.header.frame_id = "world";
  ml_msg.child_frame_id = "imu";
  ml_msg.pose.pose = getMsg(state->T_w_i_);
  // get the covariance
  Eigen::Matrix<double, 7, 7> pose_cov;
  bool covariance_success = true;
  covariance_success = conFusor_.checkCovariance(state->T_w_i_, "T_w_i covariance", &pose_cov);
  // the ROS-message wants a 6x6 covariance while we have one for 7x7
  // therefore, we need to convert the 7x7 matrix with the covariance of the quaternion into a 6x6
  // matrix with the covariance of axis angles
  Eigen::Matrix<double, 6, 6> pose_cov_6x6 = quaternionCovToYawPitchRollCov(pose_cov, state->T_w_i_.rot);
  // linearize in row-major format, while Eigen stores in column-major
  pose_cov_6x6.transposeInPlace();
  Eigen::Map<Eigen::Matrix<double, 6, 6>> pose_cov_msg(ml_msg.pose.covariance.data(), 6, 6);
  pose_cov_msg = pose_cov_6x6;
  // +++ TWIST +++
  tf::vectorEigenToMsg(state->linVel_, ml_msg.twist.twist.linear);
  // TODO (Tim) is this the correct way to get angular velocity?
  // TODO (Tim) How do we get the covariance for the angular velocity?
  // apparently this is necessary sucht that angular velocities are computed
  auto trash = state->getAngularVelocity();
  tf::vectorEigenToMsg(state->angVel_, ml_msg.twist.twist.angular);
  Eigen::Matrix<double, 6, 6> twist_cov;
  twist_cov.setZero();
  // coveriance linear <-> linear is the upper left 3x3 block of the full matrix
  Eigen::Matrix<double, 3, 3> cov_lin_lin;  // upper left 3x3 block
  covariance_success =
      covariance_success && conFusor_.checkCovariance(state->linVel_, state->linVel_, "", &cov_lin_lin);
  twist_cov.block<3, 3>(0, 0) = cov_lin_lin;
  // angVel is apparently not part of the optimization problem and never estimated
  // we therefore cannot compute the covariance yet
  /*Eigen::Matrix<double, 3, 3> cov_lin_ang;  // upper right 3x3 block
  covariance_success =
      covariance_success && conFusor_.checkCovariance(&(state->linVel_), &(state->angVel_), "", &cov_lin_ang);
  Eigen::Matrix<double, 3, 3> cov_ang_lin;  // lower left 3x3 block
  covariance_success =
      covariance_success && conFusor_.checkCovariance(&(state->angVel_), &(state->linVel_), "", &cov_ang_lin);
  Eigen::Matrix<double, 3, 3> cov_ang_ang;  // lower right 3x3 block
  covariance_success =
      covariance_success && conFusor_.checkCovariance(&(state->angVel_), &(state->angVel_), "", &cov_ang_ang);*/
  // linearize in row-major format, while Eigen stores in column-major
  twist_cov.transposeInPlace();
  Eigen::Map<Eigen::Matrix<double, 6, 6>> twist_cov_msg(ml_msg.twist.covariance.data(), 6, 6);
  twist_cov_msg = twist_cov;
  // +++ IMU BIASES +++
  tf::vectorEigenToMsg(state->accelBias_, ml_msg.accel_bias);
  tf::vectorEigenToMsg(state->gyroBias_, ml_msg.gyro_bias);
  // set the state based on whether the covariance data can be trusted
  if (covariance_success)
    ml_msg.odometry_state = 0;
  else
    ml_msg.odometry_state = 1;
  pubMaplabOdomAndImu_.publish(ml_msg);

  // Publish the latest T_w_i
  geometry_msgs::PoseStamped pose_msg;
  pose_msg.header.stamp = ros::Time(state->t_);
  pose_msg.header.frame_id = "world";
  pose_msg.pose = getMsg(state->T_w_i_);
  pubPose_.publish(pose_msg);

  // Publish an arrow for each state in the batch
  geometry_msgs::PoseArray statesMsg;
  statesMsg.header.frame_id = "/world";
  for (int i = 0; i < stateVector->size(); ++i) {
    auto state = std::dynamic_pointer_cast<const StateType>((*stateVector)[i]);
    statesMsg.poses.push_back(getMsg(state->T_w_i_));
  }
  pubStates_.publish(statesMsg);

  // Publish tfs for all active sensor and reference frames
  // todo Only supports one sensor offset for now
  ros::Time t_tf = ros::Time::now();
  std::string lidar_frame = pt.get_child("external_pose_meas.lidar").get<std::string>("frame");
  auto &T_imu_lidar_ptr = sensorFrameOffsets_[lidar_frame];
  tfBroadcaster_.sendTransform(
      tf::StampedTransform(getTfMsg(*T_imu_lidar_ptr), t_tf, "imu", lidar_frame));
  for (auto &externalReferenceFrame : referenceFrameOffsets_) {
    tfBroadcaster_.sendTransform(tf::StampedTransform(getTfMsg(*externalReferenceFrame.second),
                                                      t_tf, "world", externalReferenceFrame.first));
  }

  // Copy stuff over for publishing from the callbacks
  {
    std::lock_guard<std::mutex> lg(estimateMutex_);
    _T_imu_lidar_ = *T_imu_lidar_ptr;
  }

  publishDerived(statePtr, stateVector);
}

}  // namespace confusion
