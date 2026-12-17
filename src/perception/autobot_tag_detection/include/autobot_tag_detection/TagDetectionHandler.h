#pragma once

#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "autobot_msgs/srv/get_charuco_board_pose.hpp"
#include "autobot_tag_detection/CharucoBoardDetector.hpp"
#include "autobot_tag_detection/MarkerBoardDetector.hpp"

// Subscribes to one color image + camera_info stream, runs both detectors
// against every frame, and owns the GetCharucoBoardPose service. Marker
// board ("known object") detections are published in world frame (looked
// up via tf2 against autobot_camera_tf's static broadcast, same pattern as
// autobot_obj_segmentation); ChArUco board poses deliberately stay in
// camera frame and are only ever read back out through the service.
class TagDetectionHandler
{
public:
    TagDetectionHandler();
    ~TagDetectionHandler();

private:
    void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr aInfo);
    void onImage(const sensor_msgs::msg::Image::SharedPtr aFrame);

    void onGetCharucoBoardPose(const std::shared_ptr<autobot_msgs::srv::GetCharucoBoardPose::Request> aRequest,
                                std::shared_ptr<autobot_msgs::srv::GetCharucoBoardPose::Response> aResponse);

    std::unique_ptr<MarkerBoardDetector> mMarkerBoardDetector;
    std::unique_ptr<CharucoBoardDetector> mCharucoBoardDetector;

    std::mutex mCameraInfoMutex;
    sensor_msgs::msg::CameraInfo::SharedPtr mLatestCameraInfo;  // nullptr until first msg

    tf2_ros::Buffer mTfBuffer;
    tf2_ros::TransformListener mTfListener;

    rclcpp::Service<autobot_msgs::srv::GetCharucoBoardPose>::SharedPtr mGetCharucoBoardPoseService;

    double mPoseStalenessTimeoutSec;
    bool mLoggedFirstFrame{false};
};
