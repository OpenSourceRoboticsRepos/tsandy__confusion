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


#include "examples/include/TagTracker.h"

TagTracker::TagTracker(ros::NodeHandle& node) : node_(node),
		imageTransport_(node), tagDetector_("tag36h11",2),
		conFusor_(std::make_shared<ImuState>(tagVector_, tagIdMap_)),
		statesBatch_(NUM_PROCESS_SENSORS, NUM_UPDATE_SENSORS),
		imuPropagator_(5000) {

	confusionPath_ = ros::package::getPath("confusion");
	configFile = confusionPath_ + "/examples/" + configFile;
	std::string logFileName = confusionPath_ + "/examples/tagtracker_log.txt";
	logger_ = std::unique_ptr<confusion::Logger>(new confusion::Logger(logFileName, *conFusor_.stateVector_.front())); //ImuState(tagVector_, tagIdMap_)));

	boost::property_tree::read_info(configFile, pt);

	logData_ = pt.get<bool>("vimhe.logData");
	dropIntermediateStates_ = pt.get<bool>("vimhe.dropIntermediateStates");
	simpleDropLogic_ = pt.get<bool>("vimhe.simpleDropLogic");
	stateSpacing_ = pt.get<int>("vimhe.stateSpacing");
	maxStateTimeSpread_ = pt.get<double>("vimhe.maxStateTimeSpread");
	stateThrowoutRotThld_ = pt.get<double>("vimhe.stateThrowoutRotThld");
	stateThrowoutTransThld_ = pt.get<double>("vimhe.stateThrowoutTransThld");

	conFusor_.setSolverOptions(pt.get<int>("vimhe.numThreads"), pt.get<int>("vimhe.maxNumIterations"));
	batchSize_ = pt.get<int>("vimhe.batchSize");
	runBatch_ = pt.get<bool>("vimhe.runBatch");

	T_c_i_.trans(0) = pt.get<double>("vimhe.T_c_i.px");
	T_c_i_.trans(1) = pt.get<double>("vimhe.T_c_i.py");
	T_c_i_.trans(2) = pt.get<double>("vimhe.T_c_i.pz");
	T_c_i_.rot.w() = pt.get<double>("vimhe.T_c_i.qw");
	T_c_i_.rot.x() = pt.get<double>("vimhe.T_c_i.qx");
	T_c_i_.rot.y() = pt.get<double>("vimhe.T_c_i.qy");
	T_c_i_.rot.z() = pt.get<double>("vimhe.T_c_i.qz");

	solverParameters_.twi_init_stddev = pt.get<double>("vimhe.twi_init_stddev");
	solverParameters_.qwi_init_stddev = pt.get<double>("vimhe.qwi_init_stddev");
	solverParameters_.vwi_init_stddev = pt.get<double>("vimhe.vwi_init_stddev");
	solverParameters_.ba_init_stddev = pt.get<double>("vimhe.ba_init_stddev");
	solverParameters_.bg_init_stddev = pt.get<double>("vimhe.bg_init_stddev");
	solverParameters_.tagMeasCalibration_.ftr_init_stddev_ = pt.get<double>("vimhe.ftr_init_stddev");
	solverParameters_.t_c_i_init_stddev = pt.get<double>("vimhe.t_c_i_init_stddev");
	solverParameters_.q_c_i_init_stddev = pt.get<double>("vimhe.q_c_i_init_stddev");

	//Read the tag map from the text file if desired
	if (pt.get<bool>("vimhe.getCalFromTxt")) {
		confusion::Pose<double> T_b_ib;
		confusion::Pose<double> T_ie_e;
		Eigen::Matrix<double,4,1> b_q;
		readPammCalibration(tagVector_, tagIdMap_, T_b_ib, T_ie_e, b_q, gravity_rot_);
//		readTagPoses(tagVector_, tagIdMap_);

		//Add the tag poses to the static parameters
		Eigen::MatrixXd ftr_initialWeighting(2,2);
		ftr_initialWeighting.setIdentity();
		ftr_initialWeighting /= pt.get<double>("vimhe.ftr_init_stddev");
		Eigen::MatrixXd t_w_t_initialWeighting(3,3);
		t_w_t_initialWeighting.setIdentity();
		t_w_t_initialWeighting /= pt.get<double>("vimhe.twt_init_stddev");
		Eigen::MatrixXd q_w_t_initialWeighting(3,3);
		q_w_t_initialWeighting.setIdentity();
		q_w_t_initialWeighting /= pt.get<double>("vimhe.qwt_init_stddev");

		//Initialize the first tag, which is either completely fixed or has two rotational degrees of freedom
#ifdef OPT_GRAVITY
		conFusor_.staticParameters_.addParameter(confusion::Parameter(
				tagVector_.front()->T_w_t_.trans.data(), 3, "t_w_t" + std::to_string(tagVector_.front()->tagId_), true));
		conFusor_.staticParameters_.addParameter(confusion::Parameter(
				tagVector_.front()->T_w_t_.rot.coeffs().data(), 4, "q_w_t" + std::to_string(tagVector_.front()->tagId_), true,
				std::make_shared<confusion::QuatParam>()));
#else
		conFusor_.staticParameters_.addParameter(confusion::Parameter(
			tagVector_.front()->T_w_t_.trans.data(), 3, "t_w_t" + std::to_string(tagVector_.front()->tagId_), true));
		confusion::Parameter ftrParam(tagVector_.front()->T_w_t_.rot.coeffs().data(), 4, "q_w_t" + std::to_string(tagVector_.front()->tagId_),
				std::make_shared<confusion::FixedYawParameterization>());
		ftrParam.setInitialConstraintWeighting(ftr_initialWeighting);
		conFusor_.staticParameters_.addParameter(ftrParam);
#endif

		//Initialize all other tags
		for (int i=1; i<tagVector_.size(); ++i) {
			confusion::Parameter tagTransParam(tagVector_[i]->T_w_t_.trans.data(), 3, "t_w_t" + std::to_string(tagVector_[i]->tagId_));
			tagTransParam.setInitialConstraintWeighting(t_w_t_initialWeighting);
			confusion::Parameter tagRotParam(tagVector_[i]->T_w_t_.rot.coeffs().data(), 4, "q_w_t" + std::to_string(tagVector_[i]->tagId_), std::make_shared<confusion::QuatParam>());
			tagRotParam.setInitialConstraintWeighting(q_w_t_initialWeighting);
			conFusor_.staticParameters_.addParameter(tagTransParam);
			conFusor_.staticParameters_.addParameter(tagRotParam);
		}
	}

	//Set the initial constraint on the state
	std::vector<Eigen::MatrixXd> stateParamInitialWeightings(conFusor_.stateVector_.front()->parameters_.size());
	Eigen::MatrixXd param_weighting(3,3);
	param_weighting.setIdentity();
	param_weighting /= solverParameters_.twi_init_stddev;
	stateParamInitialWeightings[0] = param_weighting;

	param_weighting.setIdentity();
	param_weighting /= solverParameters_.qwi_init_stddev;
	stateParamInitialWeightings[1] = param_weighting;

	param_weighting.setIdentity();
	param_weighting /= solverParameters_.vwi_init_stddev;
	stateParamInitialWeightings[2] = param_weighting;

	param_weighting.setIdentity();
	param_weighting /= solverParameters_.ba_init_stddev;
	stateParamInitialWeightings[3] = param_weighting;

	param_weighting.setIdentity();
	param_weighting /= solverParameters_.bg_init_stddev;
	stateParamInitialWeightings[4] = param_weighting;

	conFusor_.stateVector_.front()->setInitialStateWeighting(stateParamInitialWeightings);


	solverParameters_.tagMeasCalibration_.tagSize_ = pt.get<double>("vimhe.tagSize");
	solverParameters_.imuCalibration_.gravityMagnitude_ = pt.get<double>("vimhe.gravityMagnitude");
	solverParameters_.wi_stddev_ = pt.get<double>("vimhe.wi_stddev");
	solverParameters_.ai_stddev_ = pt.get<double>("vimhe.ai_stddev");
	solverParameters_.bg_stddev_ = pt.get<double>("vimhe.bg_stddev");
	solverParameters_.ba_stddev_ = pt.get<double>("vimhe.ba_stddev");
	solverParameters_.tag_corner_stddev_ = pt.get<double>("vimhe.tag_corner_stddev");
	solverParameters_.initialize();

	gravity_rot_.setZero();
#ifdef OPT_GRAVITY
//	Eigen::MatrixXd gravityRotInitialWeighting(2,2);
//	gravityRotInitialWeighting.setIdentity();
//	gravityRotInitialWeighting /= solverParameters_.tagMeasCalibration_.ftr_init_stddev;
	conFusor_.addStaticParameter(confusion::Parameter(gravity_rot_.data(), 2, "g_r")); //, gravityRotInitialWeighting);
#endif
	if (pt.get<bool>("vimhe.optimizeTci")) {
		//Optimize Tct
		Eigen::MatrixXd t_c_i_initialWeighting(3,3);
		t_c_i_initialWeighting.setIdentity();
		t_c_i_initialWeighting /= solverParameters_.t_c_i_init_stddev;
		confusion::Parameter tciParam(T_c_i_.trans.data(), 3, "T_c_i");
		tciParam.setInitialConstraintWeighting(t_c_i_initialWeighting);
		conFusor_.addStaticParameter(tciParam);
		Eigen::MatrixXd q_c_i_initialWeighting(3,3);
		q_c_i_initialWeighting.setIdentity();
		q_c_i_initialWeighting /= solverParameters_.q_c_i_init_stddev;
		confusion::Parameter qciParam(T_c_i_.rot.coeffs().data(), 4, "q_c_i", std::make_shared<confusion::QuatParam>());
		qciParam.setInitialConstraintWeighting(q_c_i_initialWeighting);
		conFusor_.addStaticParameter(qciParam);
	}
	else {
		//Don't optimize Tci
		conFusor_.addStaticParameter(confusion::Parameter(T_c_i_.trans.data(), 3, "T_c_i", true));
		conFusor_.addStaticParameter(confusion::Parameter(T_c_i_.rot.coeffs().data(), 4, "q_c_i", true, std::make_shared<confusion::QuatParam>()));
	}

	auto callbackPtr = std::make_shared<confusion::SolverOverrunCallback>(newTagMeasReady_);
	conFusor_.setIterationCallback(callbackPtr);

	pubTagMarkers_ = node_.advertise<visualization_msgs::MarkerArray>("/tagMarkers", 10);
	pubStates_ = node_.advertise<geometry_msgs::PoseArray>("/states", 10);
	tagImagePub_ = imageTransport_.advertise("/detector_image", 1);
	pubState_ = node_.advertise<std_msgs::Float64MultiArray>("/pose_est_out", 10);
	pubRtState_ = node_.advertise<std_msgs::Float64MultiArray>("/rt_est_out", 10);
	pubPose_ = node_.advertise<geometry_msgs::PoseStamped>("/T_w_ie", 10);
	pubRtPose_ = node_.advertise<geometry_msgs::PoseStamped>("/T_w_ie_rt", 10);
	pubTagArray_ = node_.advertise<adrl_tag_detector::TagArray>("/tags", 10);

	//Start listening for the camera info message
	subCameraCalibration_ = node_.subscribe("/camera0/camera_info", 10,
			&TagTracker::camCalCallback, this);

	subTriggerBatch_ = node_.subscribe("/trigger_batch", 1, &TagTracker::triggerBatchCalCallback, this);

	//Start the estimator
	estimatorThread_ = std::thread(&TagTracker::runEstimator, this);
	estimatorThread_.detach();

	optimization_termination_type.set_capacity(N_termination_type);
}

void TagTracker::camCalCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
	subCameraCalibration_.shutdown();

	if (firstMeasurement_) {
		t_epoch_ = msg->header.stamp.toSec();
		firstMeasurement_ = false;
	}

	//Set the projection matrix
	solverParameters_.tagMeasCalibration_.projMat_.setZero();
	solverParameters_.tagMeasCalibration_.projMat_(0,0) = msg->P[0];
	solverParameters_.tagMeasCalibration_.projMat_(0,2) = msg->P[2];
	solverParameters_.tagMeasCalibration_.projMat_(1,1) = msg->P[5];
	solverParameters_.tagMeasCalibration_.projMat_(1,2) = msg->P[6];
	solverParameters_.tagMeasCalibration_.projMat_(2,2) = 1.0;
std::cout << "projMat:\n" << solverParameters_.tagMeasCalibration_.projMat_ << std::endl;

	//Start listening for measurements
	subImu_ = node_.subscribe("/imu0", 1000, &TagTracker::imuCallback,
			this, ros::TransportHints().tcpNoDelay());
	subImage_ = imageTransport_.subscribe("/camera0/image_rect", 2,
			&TagTracker::imageCallback, this);
	subTagArray_ = node_.subscribe<adrl_tag_detector::TagArray>("camera0/tags", 2,
			&TagTracker::tagArrayCallback, this, ros::TransportHints().tcpNoDelay());

	std::cout << "Camera info received. Starting the tracker." << std::endl;
}

TagTracker::~TagTracker() {
	//Print the final tag poses, to possibly be copied out to a configuration file
	std::cout << "Tag poses:\n";
	for (auto& tag: tagVector_) {
		std::cout << tag->tagId_ << " " << tag->T_w_t_.trans(0) << " " << tag->T_w_t_.trans(1) << " " << tag->T_w_t_.trans(2) << " " <<
				tag->T_w_t_.rot.w() << " " << tag->T_w_t_.rot.x() << " " << tag->T_w_t_.rot.y() << " " << tag->T_w_t_.rot.z() << std::endl;
	}
}

void TagTracker::imuCallback(const sensor_msgs::Imu::ConstPtr& imuMsg) {
	if (!run_)
		return;

	double t_imu_source = imuMsg->header.stamp.toSec() - t_epoch_;

	Eigen::Vector3d a(imuMsg->linear_acceleration.x,
					  imuMsg->linear_acceleration.y,
					  imuMsg->linear_acceleration.z);
	Eigen::Vector3d w(imuMsg->angular_velocity.x,
					  imuMsg->angular_velocity.y,
					  imuMsg->angular_velocity.z);

	conFusor_.addProcessMeasurement(std::make_shared<confusion::ImuMeas>(
					t_imu_source, a, w, solverParameters_.imuCalibration_, gravity_rot_));

	//Optionally publish the forward-propagated state at IMU rate
	if (forwardPropagateState_) {
		confusion::ImuMeas meas(t_imu_source, a, w, solverParameters_.imuCalibration_, gravity_rot_);
		imuPropagator_.addImuMeasurement(meas);

		if (tracking_) {
			confusion::ImuStateParameters state = imuPropagator_.propagate(t_imu_source);

			geometry_msgs::PoseStamped pose_msg = getMsg(state.T_w_i_,"/world",ros::Time(state.t()));
			pubRtPose_.publish(pose_msg);

			std_msgs::Float64MultiArray msg;
			msg.layout.dim.resize(1);
			msg.layout.dim[0].label = "state";
			msg.layout.dim[0].size = 1;
			msg.layout.dim[0].stride = 21;
			msg.data.resize(21);
			msg.data[0] = state.t_ + t_epoch_;
			msg.data[1] = 0; //State index no longer used??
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

		}
	}

//#ifdef SYNC_DEBUG
//	std::cout << "Imu meas received with stamp " << t_imu_source-t_epoch_ << std::endl;
//#endif
}

void TagTracker::imuArrayCallback(const std_msgs::Float64MultiArray::ConstPtr& imuMsg) {
    if (!run_)
		return;

	unsigned int N_imu_messages =  imuMsg->layout.dim[0].size;
    for (int i = 0; i < N_imu_messages; ++i) {
        double t_imu_source = imuMsg->data[i * 7] - t_epoch_;
        Eigen::Vector3d w(imuMsg->data[i * 7 + 1],
                          imuMsg->data[i * 7 + 2],
                          imuMsg->data[i * 7 + 3]);
        Eigen::Vector3d a(imuMsg->data[i * 7 + 4],
                          imuMsg->data[i * 7 + 5],
                          imuMsg->data[i * 7 + 6]);

        conFusor_.addProcessMeasurement(std::make_shared<confusion::ImuMeas>(
                t_imu_source, a, w, solverParameters_.imuCalibration_, gravity_rot_));
    }
//        #ifdef SYNC_DEBUG
//        	std::cout << "Imu meas received with at " << t_imu_source-t_epoch_ <<
//        		" containing " << N_imu_messages << " measurements" << std::endl;
//        #endif
}

//Note that this does not consider a pre-computed tag pose, as it is not used in the sensor fusion
void TagTracker::processTagDetections(double t, std::vector<TagDetection>& tagDetections) {
	for (int i=0; i<tagDetections.size(); ++i) {
		std::array<std::array<double,2>,4> corners;
		corners[0][0] = tagDetections[i].corners[0][0];
		corners[0][1] = tagDetections[i].corners[0][1];
		corners[1][0] = tagDetections[i].corners[1][0];
		corners[1][1] = tagDetections[i].corners[1][1];
		corners[2][0] = tagDetections[i].corners[2][0];
		corners[2][1] = tagDetections[i].corners[2][1];
		corners[3][0] = tagDetections[i].corners[3][0];
		corners[3][1] = tagDetections[i].corners[3][1];

		conFusor_.addUpdateMeasurement(std::make_shared<confusion::TagMeas>(
				t-t_epoch_, tagDetections[i].id, corners,
				T_c_i_, solverParameters_.tagMeasCalibration_));

		newTagMeasReady_ = true;
	}

#ifdef SYNC_DEBUG
	std::cout << "Added " << tagDetections.size() << " tag measurements with stamp " << t-t_epoch_ << std::endl;
//	std::cout << "Latest IMU measurement is at " << t_imu_source-t_epoch << std::endl;
#endif
}

void TagTracker::tagArrayCallback(const adrl_tag_detector::TagArray::ConstPtr& msg) {
	if (!run_)
		return;

	if (!msg->tags.empty()) {
		std::vector<TagDetection> tagDetections;
		for (int i=0; i<(msg->tags).size(); ++i) {
			tagDetections.push_back(TagDetection(msg->tags[i]));
		}
		processTagDetections(msg->header.stamp.toSec(), tagDetections);
	}
}

void TagTracker::imageCallback(const sensor_msgs::ImageConstPtr& msg) {
	if (!run_)
		return;

	cv_bridge::CvImagePtr cv_ptr;
	try {
		cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
	} catch (cv_bridge::Exception& e) {
		ROS_ERROR("TagTracker::imgaeCallback -- cv_bridge exception: %s", e.what());
		return;
	}

	//Detect tags in the image
	//todo Do this in another thread? Multithreaded tag detection?
	std::vector<TagDetection> tagDetections;
	tagDetector_.detectTags(cv_ptr->image, tagDetections);

	//Publish the image with the tags drawn on them
	cv_bridge::CvImagePtr out_cv_img(new cv_bridge::CvImage);
	out_cv_img->encoding = "rgb8";
	out_cv_img->header = msg->header;
	cv::cvtColor(cv_ptr->image, out_cv_img->image, CV_GRAY2RGB);
	tagDetector_.drawTags(out_cv_img->image,tagDetections);
	tagImagePub_.publish(out_cv_img->toImageMsg());

	if (!tagDetections.empty()) {
		//Publish a tagArray message for use in post-processing
		adrl_tag_detector::TagArray tagArrayMsg = getTagArrayMessage(msg->header.stamp, tagDetections);
		pubTagArray_.publish(tagArrayMsg);

		//Process the tag detections
		processTagDetections(msg->header.stamp.toSec(), tagDetections);
	}
}

void TagTracker::runEstimator() {
	ros::Rate loop_rate(loop_freq);

	while(run_) {
		if (!ros::ok()) {
			run_ = false;
			tracking_ = false;
			break;
		}

		ros::Time t_start = ros::Time::now();

		if (!conFusor_.assignMeasurements()) {
			loop_rate.sleep();
			continue; //No new states or measurements added, so wait for more measurements
		}
		newTagMeasReady_ = false;

		if (conFusor_.numStates() > batchSize_) {
			if (conFusor_.numStates() - batchSize_ > 1)
				std::cout << "WARNING: Had to marginalize " << conFusor_.numStates() - batchSize_ <<
					" states in one iteration. The estimator is not running fast enough." << std::endl;
std::cout << "marginalizing " << conFusor_.numStates() - batchSize_ << " of " << conFusor_.numStates() << " states. t_state_front=" << conFusor_.stateVector_.front()->t_ << std::endl;

			stateToDropIndex_ -= conFusor_.numStates() - batchSize_;

			//Optionally store the marginalized states to run a batch prboblem later
			if (runBatch_)
				conFusor_.marginalizeFrontStates(conFusor_.numStates() - batchSize_, &statesBatch_);
			else
				conFusor_.marginalizeFrontStates(conFusor_.numStates() - batchSize_);
		}

		//Remove the desired intermediate state
		//This is done here because the last Ceres problem has to be preserved until after marginalization
		if (stateToDropIndex_ > 0) {
			conFusor_.removeIntermediateState(stateToDropIndex_);
		}

		conFusor_.optimize();
		conFusor_.briefPrint();

		tracking_ = true;

//		ros::Time t_beforeDiagram = ros::Time::now();
//		Diagram diagram(conFusor_);
//		std::cout << "Drawing diagram took " << (ros::Time::now() - t_beforeDiagram).toSec() << " seconds\n";

//		controlBatchSize();

//		T_c_i_.print("T_c_i");
#ifdef OPT_GRAVITY
		std::cout << "gravity_rot: " << gravity_rot_.transpose() << std::endl;
#endif

		ros::Time t_end = ros::Time::now();
		double t_iter = (t_end-t_start).toSec();
		std::cout << "TagTracker run took " << t_iter << " sec\n" << std::endl;

		if (t_iter > 0.15)
			std::cout << "\nLong estimator iteration. It took " << t_iter << " sec.\n" << std::endl;

		publish(conFusor_.stateVector_.back(), &(conFusor_.stateVector_));

		if (logData_) {
			Eigen::VectorXd priorResidual;
			std::vector<Eigen::VectorXd> processResiduals;
			std::vector<Eigen::VectorXd> updateResiduals;
			conFusor_.getResiduals(priorResidual, processResiduals, updateResiduals);

			logger_->writeBatch(conFusor_.stateVector_);
			logger_->writeStaticParameters(conFusor_.staticParameters_, conFusor_.stateVector_.back()->t_);
			logger_->writeResiduals(priorResidual, processResiduals, updateResiduals);
		}

		//Decide if we should drop the second to most recent state
		stateToDropIndex_ = -1;
		if (dropIntermediateStates_ && conFusor_.numStates() > 2) {
			if (simpleDropLogic_) {
				//Drop every second state
				//todo Make it every x-th state instead?
				if (numStatesDropped_ >= stateSpacing_) {
					numStatesDropped_ = 0;
				}
				else {
					if (conFusor_.numStates() > 2) {
						//Remove the second to last state
						stateToDropIndex_ = conFusor_.numStates() - 2;
						++numStatesDropped_;
					}
				}
			}
			else {
				//Maintain a maximum spread between two subseqent states
				if (conFusor_.stateVector_.back()->t_ - conFusor_.stateVector_[conFusor_.numStates()-3]->t_ < maxStateTimeSpread_) {
					//If there is not sufficient motion between the two most recent states, throw out the second-to-last one
					auto state0 = std::dynamic_pointer_cast<ImuState>(conFusor_.stateVector_[conFusor_.numStates()-2]);
					auto state1 = std::dynamic_pointer_cast<ImuState>(conFusor_.stateVector_.back());
					Eigen::Matrix<double,6,1> dEEPose = state1->T_w_i_.distanceGlobal(state0->T_w_i_);

					bool removedState = false;
					double dTrans = dEEPose.tail<3>().norm();
					double dRot = dEEPose.head<3>().norm();
					if (dRot < stateThrowoutRotThld_ &&
							dTrans < stateThrowoutTransThld_) {
						stateToDropIndex_ = conFusor_.numStates() - 2;
						removedState = true;
					}

					std::cout << "State removal: dTrans=" << dTrans << ", dRot=" << dRot << ". dropped=" << removedState << std::endl;
				}
			}
		}

		loop_rate.sleep();
	}

	runEstimatorLoopDone_ = true;
}

void TagTracker::stopTracking() {
	std::cout << "Stopping tracking" << std::endl;

	//Stop the estimator and wait for it to exit
	run_ = false;
	tracking_ = false;
	while (ros::ok() && !runEstimatorLoopDone_)
		ros::Rate(10).sleep();

	//Stop tracking so that it can be started with the optimized parameters
	conFusor_.stopTracking(&statesBatch_);

	runEstimatorLoopDone_ = false;
}

void TagTracker::startTracking() {
	if (run_) {
		std::cout << "TagTracker is already running." << std::endl;
		return;
	}

	stateToDropIndex_ = -1; //Careful. This holds some internal memory and needs to be reset.

	std::cout << "Starting tracking" << std::endl;
	run_ = true;
	estimatorThread_ = std::thread(&TagTracker::runEstimator, this);
	estimatorThread_.detach();
}

void TagTracker::stopTracking(const std_msgs::Bool& msg) {
	stopTracking();
}

void TagTracker::startTracking(const std_msgs::Bool& msg) {
	startTracking();
}


// TODO: If the batch size is decreased fast, the number of states starts increasing.
// I haven't looked into this, but probably because states are only removed once they were optimized.
// This can lead to many states to marginalize with a small batch size and make the state estimator fail for all runs.
// Possible fixes are slow decrease of the batch size or reset of conFusor_.stateVector.
// TODO: Decide under which condition to decrease the bag size
// Providing a new image before the old optimization is finished leads to the termination type
//      3: ceres::USER_SUCCESS
// Currently I check for all types of non-convergence.
void TagTracker::controlBatchSize() {
    // TODO: Move config variables to vimhe_config file
    unsigned int early_terminations_threshold = 3;
    unsigned int successful_terminations_threshold = 50;
    unsigned int min_batch_size = 10;
    unsigned int decrease_batch_size = 1;
    unsigned int increase_batch_size = 1;


//      std::cout << "Termination type: " << conFusor_.summary_.termination_type << "\n";
    // Decrease counter if oldest variable (which gets deleted now) was unsuccessful.
    if (optimization_termination_type.full() && (optimization_termination_type[0] != ceres::CONVERGENCE)) {
        N_early_terminations--;
    }
    if ((conFusor_.getLastTerminationType() != ceres::CONVERGENCE)) {
        N_early_terminations++;
        N_successful_terminations = 0;
    } else {
        N_successful_terminations++;
    }

    // Save termination types in a rotating buffer, so that the oldest termination type can be removed
    optimization_termination_type.push_back(conFusor_.getLastTerminationType());

    if (N_early_terminations >= early_terminations_threshold && batchSize_ > min_batch_size) {
        batchSize_-= decrease_batch_size;
        std::cout << "Batch size decreased: " << N_early_terminations << " of the last "<< N_termination_type
                << " did not converge. New size: " << batchSize_ << "\n";

        // Reset counter and clear buffer, so that batch size is not continuously decreased
        // only because the last three frames were bad
        N_early_terminations = 0;
        optimization_termination_type.clear();
    } else if (N_successful_terminations == successful_terminations_threshold) {
        batchSize_ += increase_batch_size;
        std::cout << "Batch size increased. " << "New size: " << batchSize_ << "\n";

        // Reset counter, so that batch size is only slowly increased
        N_successful_terminations = 0;
    }
}

void TagTracker::triggerBatchCalCallback(const std_msgs::Bool& msg) {
	if (run_)
		stopTracking();

	std::cout << "Starting a batch calibration run for " << statesBatch_.size() << " states" << std::endl;

	//Activate the extrinsic calibrations
	conFusor_.staticParameters_.getParameter(T_c_i_.trans.data())->unsetConstant();
	conFusor_.staticParameters_.getParameter(T_c_i_.rot.coeffs().data())->unsetConstant();

	//Optimize Tci's as well?
//	staticParameters_[0].unsetConstant();
//	staticParameters_[1].unsetConstant();

	//todo TEMP Set the biases and linvels to zero to move away from any local minima found in the MHE
	for (int i=0; i<statesBatch_.size(); ++i) {
		auto statePtr = std::dynamic_pointer_cast<ImuState>(statesBatch_[i]);
		statePtr->accelBias_.setZero();
		statePtr->gyroBias_.setZero();
	}

	//todo TEMP Don't use either IMU for the batch problem
//	for (int i=0; i<statesBatch_.size(); ++i) {
////		auto statePtr = std::dynamic_pointer_cast<ImuState>(statesBatch_[i]);
//		statesBatch_[i]->processChains_[IMU_E]->initialized_ = false;
//		statesBatch_[i]->processChains_[IMU_B]->initialized_ = false;
//	}

	//todo Be careful! I don't want to send this to SL! Separate the publishing functions?
	publish(statesBatch_.back(), &statesBatch_);

	confusion::BatchFusor batchFusor(statesBatch_, conFusor_.staticParameters_);
	batchFusor.buildProblem();

	Eigen::VectorXd priorResidual; priorResidual.resize(0);
	std::vector<Eigen::VectorXd> processResiduals;
	std::vector<Eigen::VectorXd> updateResiduals;
	batchFusor.getResiduals(processResiduals, updateResiduals);

	batchFusor.optimize();

	batchFusor.printParameterCovariance(T_c_i_.trans.data(),"t_c_i");
	batchFusor.printParameterCovariance(T_c_i_.rot.coeffs().data(),"q_c_i");

	//todo Be careful! I don't want to send this to SL! Separate the publishing functions?
	publish(statesBatch_.back(), &statesBatch_);

T_c_i_.print("T_c_i");
(tagVector_[tagIdMap_[36]]->T_w_t_.inverse() * tagVector_[tagIdMap_[42]]->T_w_t_.inverse()).print("T_35_42");
//conFusor_.stateVector_.front()->print();

	processResiduals.clear();
	updateResiduals.clear();
	batchFusor.getResiduals(processResiduals, updateResiduals);

	if (logData_) {
		logger_->writeBatch(batchFusor.stateVector_);
		logger_->writeStaticParameters(conFusor_.staticParameters_, statesBatch_.back()->t_);
		logger_->writeResiduals(priorResidual, processResiduals, updateResiduals);
	}

	//todo Calibration file for VI?
//	writePammCalibration(tagVector_, tagIdMap_, T_b_ib_, T_ie_e_, b_q_, gravity_rot_);

	//Reset the status of the extrinsic calibration parameters
	if (!pt.get<bool>("vimhe.optimizeTci")) {
		conFusor_.staticParameters_.getParameter(T_c_i_.trans.data())->setConstant();
		conFusor_.staticParameters_.getParameter(T_c_i_.rot.coeffs().data())->setConstant();
	}

//	//Calibrate the Leica system
//	confusion::Pose<double> T_t0_w = tagVector_[tagIdMap_[72]]->T_w_t_.inverse();
//
//	std::string trajLogName = confusionPath_ + "/data/estimatedTrajectory.txt";
//	TrajectoryLog trajLog(trajLogName);
//
////	fitGroundTruthData(statesBatch_);
//	std::vector<double> timeVector(statesBatch_.size());
//	std::vector<confusion::Pose<double>> poseVector(statesBatch_.size());
//	for (int i=0; i<statesBatch_.size(); ++i) {
//		auto hyaState = std::dynamic_pointer_cast<ImuState>(statesBatch_[i]);
//		timeVector[i] = hyaState->t_ + t_epoch_ - t_offset;
//		poseVector[i] = T_t0_w * hyaState->T_w_i_;
//
//		trajLog.writeLine(hyaState->t_ + t_epoch_ - t_offset, T_t0_w * hyaState->T_w_i_);
//	}
//
//	fitGroundTruthData2(timeVector, poseVector, confusionPath_, confusion::Pose<double>()); //t_epoch_); //T_t0_w);

	//Empty the batch states to start logging for another batch problem
	statesBatch_.reset();

	//Now restart the estimator
	startTracking();
}

void TagTracker::publish(std::shared_ptr<confusion::State> statePtr, const confusion::StateVector* stateVector) {
	//Publish the most recent state for use in SL
	auto state = std::dynamic_pointer_cast<ImuState>(statePtr);

	if (forwardPropagateState_) {
		imuPropagator_.update(state->getParameterStruct());
	}

	//todo Remove the unused entried from this message
	std_msgs::Float64MultiArray msg;
	msg.layout.dim.resize(1);
	msg.layout.dim[0].label = "state";
	msg.layout.dim[0].size = 1;
	msg.layout.dim[0].stride = 21;
	msg.data.resize(21);
	msg.data[0] = state->t_ + t_epoch_;
	msg.data[1] = 0; //State index no longer used??
	msg.data[2] = state->T_w_i_.trans.x();
	msg.data[3] = state->T_w_i_.trans.y();
	msg.data[4] = state->T_w_i_.trans.z();
	msg.data[5] = state->T_w_i_.rot.w();
	msg.data[6] = state->T_w_i_.rot.x();
	msg.data[7] = state->T_w_i_.rot.y();
	msg.data[8] = state->T_w_i_.rot.z();
	msg.data[9] = 0.0; //angVel.x(); //todo This doesn't work because the latest state doesn't yet have the IMU measurements applied. Just get AngVel from IMU measurements.
	msg.data[10] = 0.0; //angVel.y();
	msg.data[11] = 0.0; //angVel.z();
	msg.data[12] = state->linVel_.x();
	msg.data[13] = state->linVel_.y();
	msg.data[14] = state->linVel_.z();
	msg.data[15] = state->accelBias_.x();
	msg.data[16] = state->accelBias_.y();
	msg.data[17] = state->accelBias_.z();
	msg.data[18] = state->gyroBias_.x();
	msg.data[19] = state->gyroBias_.y();
	msg.data[20] = state->gyroBias_.z();
	pubState_.publish(msg);

	//Publish the latest T_w_i
	geometry_msgs::PoseStamped pose_msg;
	pose_msg.header.stamp = ros::Time(state->t_);
	pose_msg.header.frame_id = "world";
	pose_msg.pose.position.x = state->T_w_i_.trans.x();
	pose_msg.pose.position.y = state->T_w_i_.trans.y();
	pose_msg.pose.position.z = state->T_w_i_.trans.z();
	pose_msg.pose.orientation.w = state->T_w_i_.rot.w();
	pose_msg.pose.orientation.x = state->T_w_i_.rot.x();
	pose_msg.pose.orientation.y = state->T_w_i_.rot.y();
	pose_msg.pose.orientation.z = state->T_w_i_.rot.z();
	pubPose_.publish(pose_msg);

	//Publish a marker for each tag
	visualization_msgs::MarkerArray markerArray;
	visualization_msgs::Marker marker;
	marker.header.stamp = ros::Time::now();
	marker.header.frame_id = "/world";
	marker.type = visualization_msgs::Marker::CUBE;
	marker.action = visualization_msgs::Marker::MODIFY;
	marker.scale.x = 0.2;
	marker.scale.y = 0.2;
	marker.scale.z = 0.01;
	marker.color.a = 1.0; // Don't forget to set the alpha!
	marker.color.r = 1.0;
	marker.color.g = 1.0;
	marker.color.b = 1.0;
	for (int i=0; i<tagVector_.size(); ++i) {
		confusion::Pose<double> T_w_t = tagVector_[i]->T_w_t_;
		marker.id = i;
		marker.pose = getMsg(T_w_t);
		markerArray.markers.push_back(marker);
	}
	pubTagMarkers_.publish(markerArray);

	//Publish an arrow for each state in the batch
	geometry_msgs::PoseArray statesMsg;
	statesMsg.header.frame_id = "/world";
	for (int i=0; i<stateVector->size(); ++i) {
		auto state = std::dynamic_pointer_cast<const ImuState>((*stateVector)[i]);
		statesMsg.poses.push_back(getMsg(state->T_w_i_));
	}
	pubStates_.publish(statesMsg);
}

int main(int argc, char** argv) {
	google::InitGoogleLogging(argv[0]);

	ros::init(argc, argv, "TagTracker");
	ros::NodeHandle nh;

	TagTracker tagTracker(nh);

	ros::spin();

	return 0;
}
