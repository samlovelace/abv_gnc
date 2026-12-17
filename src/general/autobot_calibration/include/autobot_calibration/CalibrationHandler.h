#ifndef CALIBRATION_HANDLER_H
#define CALIBRATION_HANDLER_H

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <sensor_msgs/msg/camera_info.hpp>

#include "autobot_config/ManipConfigManager.h"
#include "autobot_calibration/HandEyeCalibrationStateMachine.h"
#include "autobot_msgs/action/calibrate_hand_eye.hpp"
#include "autobot_msgs/srv/solve_ik.hpp"
#include "autobot_msgs/srv/get_charuco_board_pose.hpp"
#include "autobot_msgs/msg/manipulator_state.hpp"
#include "autobot_msgs/msg/manip_hardware_state.hpp"

class CalibrationHandler
{
public:
    CalibrationHandler();
    ~CalibrationHandler();

private:
    using CalibrateHandEye = autobot_msgs::action::CalibrateHandEye;
    using GoalHandle = rclcpp_action::ServerGoalHandle<CalibrateHandEye>;

    rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID& aUuid,
                                            std::shared_ptr<const CalibrateHandEye::Goal> aGoal);
    rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle> aGoalHandle);
    void handleAccepted(const std::shared_ptr<GoalHandle> aGoalHandle);

    void tick();
    void publishFeedback();

    void armStateCallback(const autobot_msgs::msg::ManipulatorState::SharedPtr aMsg);
    void hardwareStateCallback(const autobot_msgs::msg::ManipHardwareState::SharedPtr aMsg);
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr aMsg);

    // Broadcasts aCameraPoseWorld as the world->camera static transform
    void broadcastCameraExtrinsics(const geometry_msgs::msg::Pose& aCameraPoseWorld);

    // Overwrites perception.yaml's CameraExtrinsics block with
    // aCameraPoseWorld and reloads PercepConfigManager
    bool persistCameraExtrinsics(const geometry_msgs::msg::Pose& aCameraPoseWorld, std::string& aMessageOut);

    // Eye-to-hand cv::calibrateHandEye wrapper - see the inversion comment
    // in the .cpp for why the "gripper" poses fed in are inverted.
    bool computeHandEye(const std::vector<geometry_msgs::msg::Pose>& aGripperPosesWorld,
                         const std::vector<geometry_msgs::msg::Pose>& aBoardPosesCamera,
                         geometry_msgs::msg::Pose& aCameraToWorldOut, std::string& aMessageOut);

    ManipConfigManager::Config mConfig;
    std::string mCharucoBoardName;

    HandEyeCalibrationStateMachine mStateMachine;

    rclcpp_action::Server<CalibrateHandEye>::SharedPtr mActionServer;
    std::mutex mGoalMutex;
    std::shared_ptr<GoalHandle> mGoalHandle;

    // Separate client node for blocking manip/solve_cal_ik and
    // tag_detection/get_charuco_board_pose calls - mirrors
    // ManipPlannerHandler::mClientNode (this node's own callbacks run on
    // RosTopicManager's single-threaded executor, so a bare future.get()
    // there would deadlock).
    rclcpp::Node::SharedPtr mClientNode;
    rclcpp::Client<autobot_msgs::srv::SolveIk>::SharedPtr mSolveCalIkClient;
    rclcpp::Client<autobot_msgs::srv::GetCharucoBoardPose>::SharedPtr mGetBoardPoseClient;

    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> mBroadcaster;

    rclcpp::TimerBase::SharedPtr mTickTimer;
};
#endif  // CALIBRATION_HANDLER_H
