#include "autobot_calibration/CalibrationHandler.h"

#include <chrono>
#include <fstream>

#include <plog/Log.h>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <yaml-cpp/yaml.h>

#include "autobot_common/RosTopicManager.h"
#include "autobot_config/PercepConfigManager.h"
#include "autobot_config/Util.hpp"
#include "autobot_msgs/msg/joint_position_waypoint.hpp"

namespace {
constexpr const char* kActionName = "calibration/hand_eye";
constexpr const char* kSolveCalIkService = "manip/solve_cal_ik";
constexpr const char* kGetBoardPoseService = "tag_detection/get_charuco_board_pose";
constexpr const char* kArmStateTopic = "arm/state";
constexpr const char* kHardwareStateTopic = "arm/hardware/state";
constexpr const char* kJointWaypointTopic = "arm/joint_position_waypoint";
constexpr const char* kCameraInfoTopic = "/camera/camera/color/camera_info";
constexpr double kTickRateHz = 5.0;

Eigen::Isometry3d poseToIsometry(const geometry_msgs::msg::Pose& aPose)
{
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    iso.translation() = Eigen::Vector3d(aPose.position.x, aPose.position.y, aPose.position.z);
    iso.linear() =
        Eigen::Quaterniond(aPose.orientation.w, aPose.orientation.x, aPose.orientation.y, aPose.orientation.z).toRotationMatrix();
    return iso;
}

geometry_msgs::msg::Pose isometryToPose(const Eigen::Isometry3d& aIso)
{
    geometry_msgs::msg::Pose pose;
    const Eigen::Vector3d t = aIso.translation();
    const Eigen::Quaterniond q(aIso.linear());
    pose.position.x = t.x();
    pose.position.y = t.y();
    pose.position.z = t.z();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    return pose;
}

void isometryToCv(const Eigen::Isometry3d& aIso, cv::Mat& aRout, cv::Mat& aTout)
{
    aRout = cv::Mat(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            aRout.at<double>(r, c) = aIso.linear()(r, c);
        }
    }
    const Eigen::Vector3d t = aIso.translation();
    aTout = (cv::Mat_<double>(3, 1) << t.x(), t.y(), t.z());
}
}  // namespace

CalibrationHandler::CalibrationHandler()
    : mConfig(ManipConfigManager::getInstance()->getConfig()),
      mStateMachine(
          mConfig.executor,
          [this](const geometry_msgs::msg::Pose& aBoardPoseWorld, std::vector<double>& aJointsOut, std::string& aMessageOut) {
              auto request = std::make_shared<autobot_msgs::srv::SolveIk::Request>();
              request->goal_pose.header.frame_id = "world";
              request->goal_pose.pose = aBoardPoseWorld;
              request->max_attempts = 0;

              auto future = mSolveCalIkClient->async_send_request(request);
              if (rclcpp::spin_until_future_complete(mClientNode, future, std::chrono::seconds(5)) !=
                  rclcpp::FutureReturnCode::SUCCESS)
              {
                  aMessageOut = "Timed out waiting for " + std::string(kSolveCalIkService);
                  return false;
              }

              auto result = future.get();
              aMessageOut = result->message;
              if (!result->success) return false;
              aJointsOut = result->joint_positions;
              return true;
          },
          [this](const std::vector<double>& aPositions) {
              autobot_msgs::msg::JointPositionWaypoint msg;
              msg.positions = aPositions;
              msg.tolerances = std::vector<double>(aPositions.size(), mConfig.executor.jointTolerance);
              RosTopicManager::getInstance()->publishMessage<autobot_msgs::msg::JointPositionWaypoint>(kJointWaypointTopic, msg);
          },
          [this](geometry_msgs::msg::Pose& aBoardPoseCameraOut, std::string& aMessageOut) {
              auto request = std::make_shared<autobot_msgs::srv::GetCharucoBoardPose::Request>();
              request->board_name = mCharucoBoardName;

              auto future = mGetBoardPoseClient->async_send_request(request);
              if (rclcpp::spin_until_future_complete(mClientNode, future, std::chrono::seconds(5)) !=
                  rclcpp::FutureReturnCode::SUCCESS)
              {
                  aMessageOut = "Timed out waiting for " + std::string(kGetBoardPoseService);
                  return false;
              }

              auto result = future.get();
              aMessageOut = result->message;
              if (!result->success) return false;
              aBoardPoseCameraOut = result->board_pose.pose;
              return true;
          },
          [this](const std::vector<geometry_msgs::msg::Pose>& aGripperPosesWorld,
                 const std::vector<geometry_msgs::msg::Pose>& aBoardPosesCamera,
                 geometry_msgs::msg::Pose& aCameraToWorldOut, std::string& aMessageOut) {
              return computeHandEye(aGripperPosesWorld, aBoardPosesCamera, aCameraToWorldOut, aMessageOut);
          })
{
    const auto& tagConfig = PercepConfigManager::getInstance()->getTagDetectionConfig();
    if (!tagConfig.mCharucoBoards.empty())
    {
        mCharucoBoardName = tagConfig.mCharucoBoards.front().mName;
    }
    else
    {
        LOGW << "No CharucoBoards configured in perception.yaml - calibration runs will fail to acquire targets";
    }

    auto topicManager = RosTopicManager::getInstance();

    mClientNode = rclcpp::Node::make_shared("calibration_client");
    mSolveCalIkClient = mClientNode->create_client<autobot_msgs::srv::SolveIk>(kSolveCalIkService);
    mGetBoardPoseClient = mClientNode->create_client<autobot_msgs::srv::GetCharucoBoardPose>(kGetBoardPoseService);

    mBroadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(topicManager);

    topicManager->createSubscriber<autobot_msgs::msg::ManipulatorState>(
        kArmStateTopic, std::bind(&CalibrationHandler::armStateCallback, this, std::placeholders::_1));

    topicManager->createSubscriber<autobot_msgs::msg::ManipHardwareState>(
        kHardwareStateTopic, std::bind(&CalibrationHandler::hardwareStateCallback, this, std::placeholders::_1));

    topicManager->createSubscriber<sensor_msgs::msg::CameraInfo>(
        kCameraInfoTopic, std::bind(&CalibrationHandler::cameraInfoCallback, this, std::placeholders::_1));

    topicManager->createPublisher<autobot_msgs::msg::JointPositionWaypoint>(kJointWaypointTopic);

    mActionServer = rclcpp_action::create_server<CalibrateHandEye>(
        topicManager, kActionName,
        std::bind(&CalibrationHandler::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&CalibrationHandler::handleCancel, this, std::placeholders::_1),
        std::bind(&CalibrationHandler::handleAccepted, this, std::placeholders::_1));

    const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(1.0 / kTickRateHz));
    mTickTimer = topicManager->create_wall_timer(period, std::bind(&CalibrationHandler::tick, this));

    // Bootstrap: re-broadcast whatever extrinsics are already in
    // perception.yaml immediately, so nothing regresses now that
    // autobot_camera_tf no longer runs. Also seeds the state machine's
    // sampling math with this (possibly still-rough) estimate of the
    // camera's world pose.
    const auto& extrinsics = PercepConfigManager::getInstance()->getCameraExtrinsicsConfig();
    geometry_msgs::msg::Pose cameraPoseWorld;
    cameraPoseWorld.position.x = extrinsics.mTranslationXYZ.x();
    cameraPoseWorld.position.y = extrinsics.mTranslationXYZ.y();
    cameraPoseWorld.position.z = extrinsics.mTranslationXYZ.z();
    cameraPoseWorld.orientation.x = extrinsics.mRotationQuaternionXYZW[0];
    cameraPoseWorld.orientation.y = extrinsics.mRotationQuaternionXYZW[1];
    cameraPoseWorld.orientation.z = extrinsics.mRotationQuaternionXYZW[2];
    cameraPoseWorld.orientation.w = extrinsics.mRotationQuaternionXYZW[3];

    mStateMachine.setCameraExtrinsicsPriorWorld(cameraPoseWorld);
    broadcastCameraExtrinsics(cameraPoseWorld);
}

CalibrationHandler::~CalibrationHandler() = default;

rclcpp_action::GoalResponse CalibrationHandler::handleGoal(const rclcpp_action::GoalUUID& /*aUuid*/,
                                                             std::shared_ptr<const CalibrateHandEye::Goal> aGoal)
{
    if (mStateMachine.isRunning())
    {
        LOGW << "Rejecting calibration goal - a run is already in progress";
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (aGoal->num_samples <= 0)
    {
        LOGW << "Rejecting calibration goal - num_samples must be > 0";
        return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse CalibrationHandler::handleCancel(const std::shared_ptr<GoalHandle> /*aGoalHandle*/)
{
    return rclcpp_action::CancelResponse::ACCEPT;
}

void CalibrationHandler::handleAccepted(const std::shared_ptr<GoalHandle> aGoalHandle)
{
    {
        std::lock_guard<std::mutex> lk(mGoalMutex);
        mGoalHandle = aGoalHandle;
    }
    LOGI << "Starting calibration run: num_samples=" << aGoalHandle->get_goal()->num_samples
         << " charuco_board='" << mCharucoBoardName << "'";
    mStateMachine.start(aGoalHandle->get_goal()->num_samples);
    publishFeedback();
}

void CalibrationHandler::armStateCallback(const autobot_msgs::msg::ManipulatorState::SharedPtr aMsg)
{
    mStateMachine.setLatestArmState(*aMsg);
}

void CalibrationHandler::hardwareStateCallback(const autobot_msgs::msg::ManipHardwareState::SharedPtr aMsg)
{
    mStateMachine.setLatestTaskPoseWorld(aMsg->task_pose);
}

void CalibrationHandler::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr aMsg)
{
    HandEyeCalibrationStateMachine::CameraIntrinsics intrinsics;
    intrinsics.fx = aMsg->k[0];
    intrinsics.fy = aMsg->k[4];
    intrinsics.cx = aMsg->k[2];
    intrinsics.cy = aMsg->k[5];
    intrinsics.width = static_cast<int>(aMsg->width);
    intrinsics.height = static_cast<int>(aMsg->height);
    mStateMachine.setCameraIntrinsics(intrinsics);
}

void CalibrationHandler::tick()
{
    std::shared_ptr<GoalHandle> goalHandle;
    {
        std::lock_guard<std::mutex> lk(mGoalMutex);
        goalHandle = mGoalHandle;
    }

    if (!goalHandle)
    {
        return;
    }

    if (goalHandle->is_canceling())
    {
        mStateMachine.abort("Canceled by user");

        auto result = std::make_shared<CalibrateHandEye::Result>();
        result->success = false;
        result->message = "Canceled by user";
        result->samples_collected = mStateMachine.currentSample();
        goalHandle->canceled(result);

        std::lock_guard<std::mutex> lk(mGoalMutex);
        mGoalHandle.reset();
        return;
    }

    if (mStateMachine.tick())
    {
        publishFeedback();
    }

    if (mStateMachine.state() == HandEyeCalibrationStateMachine::State::SUCCEEDED)
    {
        const geometry_msgs::msg::Pose cameraToWorld = mStateMachine.cameraToWorldResult();

        std::string persistMessage;
        if (!persistCameraExtrinsics(cameraToWorld, persistMessage))
        {
            LOGW << "Calibration succeeded but failed to persist perception.yaml: " << persistMessage;
        }
        else
        {
            broadcastCameraExtrinsics(cameraToWorld);
        }

        auto result = std::make_shared<CalibrateHandEye::Result>();
        result->success = true;
        result->message = "ok";
        result->camera_to_world = cameraToWorld;
        result->samples_collected = mStateMachine.currentSample();
        goalHandle->succeed(result);

        std::lock_guard<std::mutex> lk(mGoalMutex);
        mGoalHandle.reset();
    }
    else if (mStateMachine.state() == HandEyeCalibrationStateMachine::State::FAILED)
    {
        auto result = std::make_shared<CalibrateHandEye::Result>();
        result->success = false;
        result->message = mStateMachine.message();
        result->samples_collected = mStateMachine.currentSample();
        goalHandle->abort(result);

        std::lock_guard<std::mutex> lk(mGoalMutex);
        mGoalHandle.reset();
    }
}

void CalibrationHandler::publishFeedback()
{
    std::shared_ptr<GoalHandle> goalHandle;
    {
        std::lock_guard<std::mutex> lk(mGoalMutex);
        goalHandle = mGoalHandle;
    }
    if (!goalHandle) return;

    auto feedback = std::make_shared<CalibrateHandEye::Feedback>();
    feedback->current_sample = mStateMachine.currentSample();
    feedback->total_samples = mStateMachine.totalSamples();
    feedback->message = mStateMachine.message();
    feedback->latest_board_pose_camera_frame = mStateMachine.latestBoardPoseCameraFrame();

    using State = HandEyeCalibrationStateMachine::State;
    switch (mStateMachine.state())
    {
        case State::SAMPLING_POSE:
        case State::SOLVING_IK:
            feedback->state = CalibrateHandEye::Feedback::PLANNING;
            break;
        case State::MOVING:
            feedback->state = CalibrateHandEye::Feedback::MOVING;
            break;
        case State::ACQUIRING_TARGET:
            feedback->state = CalibrateHandEye::Feedback::ACQUIRING_TARGET;
            break;
        case State::COMPUTING:
            feedback->state = CalibrateHandEye::Feedback::COMPUTING;
            break;
        case State::SUCCEEDED:
            feedback->state = CalibrateHandEye::Feedback::SUCCEEDED;
            break;
        case State::FAILED:
            feedback->state = CalibrateHandEye::Feedback::FAILED;
            break;
        default:
            feedback->state = CalibrateHandEye::Feedback::PLANNING;
            break;
    }

    goalHandle->publish_feedback(feedback);
}

void CalibrationHandler::broadcastCameraExtrinsics(const geometry_msgs::msg::Pose& aCameraPoseWorld)
{
    const auto& extrinsics = PercepConfigManager::getInstance()->getCameraExtrinsicsConfig();

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = RosTopicManager::getInstance()->now();
    transform.header.frame_id = extrinsics.mWorldFrame;
    transform.child_frame_id = extrinsics.mCameraFrame;
    transform.transform.translation.x = aCameraPoseWorld.position.x;
    transform.transform.translation.y = aCameraPoseWorld.position.y;
    transform.transform.translation.z = aCameraPoseWorld.position.z;
    transform.transform.rotation = aCameraPoseWorld.orientation;

    mBroadcaster->sendTransform(transform);
}

bool CalibrationHandler::persistCameraExtrinsics(const geometry_msgs::msg::Pose& aCameraPoseWorld, std::string& aMessageOut)
{
    try
    {
        const std::string configFilePath = util::getConfigPath("perception.yaml").string();
        YAML::Node config = YAML::LoadFile(configFilePath);

        config["CameraExtrinsics"]["TranslationXYZ"] =
            std::vector<double>{aCameraPoseWorld.position.x, aCameraPoseWorld.position.y, aCameraPoseWorld.position.z};
        config["CameraExtrinsics"]["RotationQuaternionXYZW"] = std::vector<double>{
            aCameraPoseWorld.orientation.x, aCameraPoseWorld.orientation.y, aCameraPoseWorld.orientation.z,
            aCameraPoseWorld.orientation.w};

        std::ofstream fout(configFilePath);
        fout << config;
        fout.close();

        PercepConfigManager::getInstance()->loadConfiguration();
        return true;
    }
    catch (const std::exception& e)
    {
        aMessageOut = e.what();
        return false;
    }
}

bool CalibrationHandler::computeHandEye(const std::vector<geometry_msgs::msg::Pose>& aGripperPosesWorld,
                                         const std::vector<geometry_msgs::msg::Pose>& aBoardPosesCamera,
                                         geometry_msgs::msg::Pose& aCameraToWorldOut, std::string& aMessageOut)
{
    if (aGripperPosesWorld.size() < 3 || aGripperPosesWorld.size() != aBoardPosesCamera.size())
    {
        aMessageOut = "Need at least 3 matched (gripper pose, board pose) sample pairs";
        return false;
    }

    std::vector<cv::Mat> R_gripper2base, t_gripper2base, R_target2cam, t_target2cam;

    for (size_t i = 0; i < aGripperPosesWorld.size(); ++i)
    {
        // This setup is eye-to-hand (fixed overhead camera, moving target on
        // the wrist), not the eye-in-hand case cv::calibrateHandEye is
        // written for. The standard workaround: feed the INVERTED
        // end-effector pose (T_base_gripper, i.e. task_pose.inverse()) into
        // the "gripper2base" slot. With that inversion, the function's
        // "cam2gripper" output is actually T_world_camera - the camera's
        // pose in the world/vehicle frame, which is what this calibration is
        // actually solving for. Getting this inversion backwards produces a
        // plausible-looking but WRONG transform - do not remove it.
        const Eigen::Isometry3d worldToGripper = poseToIsometry(aGripperPosesWorld[i]).inverse();
        cv::Mat Rg, tg;
        isometryToCv(worldToGripper, Rg, tg);
        R_gripper2base.push_back(Rg);
        t_gripper2base.push_back(tg);

        const Eigen::Isometry3d boardToCamera = poseToIsometry(aBoardPosesCamera[i]);
        cv::Mat Rt, tt;
        isometryToCv(boardToCamera, Rt, tt);
        R_target2cam.push_back(Rt);
        t_target2cam.push_back(tt);
    }

    cv::Mat R_cam2gripper, t_cam2gripper;
    cv::calibrateHandEye(R_gripper2base, t_gripper2base, R_target2cam, t_target2cam, R_cam2gripper, t_cam2gripper);

    Eigen::Isometry3d cameraToWorld = Eigen::Isometry3d::Identity();
    Eigen::Matrix3d rot;
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            rot(r, c) = R_cam2gripper.at<double>(r, c);
        }
    }
    cameraToWorld.linear() = rot;
    cameraToWorld.translation() =
        Eigen::Vector3d(t_cam2gripper.at<double>(0), t_cam2gripper.at<double>(1), t_cam2gripper.at<double>(2));

    aCameraToWorldOut = isometryToPose(cameraToWorld);
    aMessageOut = "ok";
    return true;
}
