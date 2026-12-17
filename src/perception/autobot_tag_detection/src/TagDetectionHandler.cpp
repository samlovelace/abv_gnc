#include "autobot_tag_detection/TagDetectionHandler.h"

#include <eigen3/Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <plog/Log.h>
#include <tf2/exceptions.h>

#include "autobot_common/RosTopicManager.h"
#include "autobot_config/PercepConfigManager.h"
#include "autobot_msgs/msg/tag_detection.hpp"

namespace {

constexpr const char* kImageTopic = "/camera/camera/color/image_raw";
constexpr const char* kCameraInfoTopic = "/camera/camera/color/camera_info";
constexpr const char* kDetectionsTopic = "tag_detection/detections";
constexpr const char* kGetCharucoBoardPoseService = "tag_detection/get_charuco_board_pose";
constexpr double kPoseStalenessTimeoutSec = 2.0;

Eigen::Affine3d transformToEigenAffine(const geometry_msgs::msg::Transform& t)
{
    const Eigen::Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
    const Eigen::Translation3d translation(t.translation.x, t.translation.y, t.translation.z);
    return translation * q;
}

Eigen::Affine3d rvecTvecToEigenAffine(const cv::Vec3d& rvec, const cv::Vec3d& tvec)
{
    cv::Mat rot3x3;
    cv::Rodrigues(rvec, rot3x3);

    Eigen::Matrix3d r;
    for(int row = 0; row < 3; ++row)
    {
        for(int col = 0; col < 3; ++col)
        {
            r(row, col) = rot3x3.at<double>(row, col);
        }
    }

    return Eigen::Translation3d(tvec[0], tvec[1], tvec[2]) * Eigen::Quaterniond(r);
}

// Manual bgr8/rgb8 decode (same pattern as autobot_obj_detection's
// ObjectDetectionHandler::frameCallback) - deliberately not cv_bridge, see
// CMakeLists.txt's comment on why that would double-load two OpenCV ABIs
// in this process.
cv::Mat imageMsgToBgrMat(const sensor_msgs::msg::Image& aMsg)
{
    if(aMsg.encoding == "bgr8")
    {
        return cv::Mat(aMsg.height, aMsg.width, CV_8UC3,
                        const_cast<uint8_t*>(aMsg.data.data()), aMsg.step);
    }
    if(aMsg.encoding == "rgb8")
    {
        cv::Mat rgb(aMsg.height, aMsg.width, CV_8UC3,
                    const_cast<uint8_t*>(aMsg.data.data()), aMsg.step);
        cv::Mat bgr;
        cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
        return bgr;
    }
    throw std::runtime_error("unsupported encoding: " + aMsg.encoding);
}

}  // namespace

TagDetectionHandler::TagDetectionHandler()
    : mTfBuffer(RosTopicManager::getInstance()->get_clock())
    , mTfListener(mTfBuffer)
    , mPoseStalenessTimeoutSec(kPoseStalenessTimeoutSec)
{
    const auto& cfg = PercepConfigManager::getInstance()->getTagDetectionConfig();

    mMarkerBoardDetector = std::make_unique<MarkerBoardDetector>(cfg.mMarkerBoards);
    mCharucoBoardDetector = std::make_unique<CharucoBoardDetector>(cfg.mCharucoBoards);

    auto topicManager = RosTopicManager::getInstance();

    topicManager->createSubscriber<sensor_msgs::msg::CameraInfo>(
        kCameraInfoTopic, std::bind(&TagDetectionHandler::onCameraInfo, this, std::placeholders::_1));

    topicManager->createSubscriber<sensor_msgs::msg::Image>(
        kImageTopic, std::bind(&TagDetectionHandler::onImage, this, std::placeholders::_1));

    topicManager->createPublisher<autobot_msgs::msg::TagDetection>(kDetectionsTopic);

    mGetCharucoBoardPoseService = topicManager->create_service<autobot_msgs::srv::GetCharucoBoardPose>(
        kGetCharucoBoardPoseService,
        std::bind(&TagDetectionHandler::onGetCharucoBoardPose, this, std::placeholders::_1, std::placeholders::_2));
}

TagDetectionHandler::~TagDetectionHandler() = default;

void TagDetectionHandler::onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr aInfo)
{
    std::lock_guard<std::mutex> lock(mCameraInfoMutex);
    mLatestCameraInfo = aInfo;
}

void TagDetectionHandler::onImage(const sensor_msgs::msg::Image::SharedPtr aFrame)
{
    sensor_msgs::msg::CameraInfo::SharedPtr info;
    {
        std::lock_guard<std::mutex> lock(mCameraInfoMutex);
        info = mLatestCameraInfo;
    }
    if(!info)
    {
        LOGW << "No CameraInfo cached yet, dropping frame";
        return;
    }

    cv::Mat frame;
    try
    {
        frame = imageMsgToBgrMat(*aFrame);
    }
    catch(const std::exception& e)
    {
        LOGE << e.what();
        return;
    }

    if(!mLoggedFirstFrame)
    {
        mLoggedFirstFrame = true;
        LOGI << "First image frame received: " << aFrame->width << "x" << aFrame->height
             << " encoding=" << aFrame->encoding << " frame_id=" << aFrame->header.frame_id;
    }

    const cv::Mat cameraMatrix(3, 3, CV_64F, const_cast<double*>(info->k.data()));
    cv::Mat distCoeffs;
    if(info->d.empty())
    {
        distCoeffs = cv::Mat::zeros(5, 1, CV_64F);
    }
    else
    {
        distCoeffs = cv::Mat(static_cast<int>(info->d.size()), 1, CV_64F, const_cast<double*>(info->d.data()));
    }

    // ChArUco boards: camera frame, cached for the service - independent of
    // marker boards and the world-frame tf2 lookup below.
    mCharucoBoardDetector->detect(frame, cameraMatrix, distCoeffs, aFrame->header);

    auto results = mMarkerBoardDetector->detect(frame, cameraMatrix, distCoeffs);
    if(results.empty())
    {
        return;
    }

    const auto& extrinsicsCfg = PercepConfigManager::getInstance()->getCameraExtrinsicsConfig();

    Eigen::Affine3d cameraToWorld;
    try
    {
        const auto transform = mTfBuffer.lookupTransform(extrinsicsCfg.mWorldFrame, aFrame->header.frame_id, aFrame->header.stamp);
        cameraToWorld = transformToEigenAffine(transform.transform);
    }
    catch(const tf2::TransformException& e)
    {
        LOGW << "Could not look up " << extrinsicsCfg.mWorldFrame << " -> " << aFrame->header.frame_id
             << " (" << e.what() << "), dropping marker board detections for this frame";
        return;
    }

    for(const auto& result : results)
    {
        const Eigen::Affine3d worldToObject = cameraToWorld * rvecTvecToEigenAffine(result.rvec, result.tvec);
        const Eigen::Vector3d p = worldToObject.translation();
        const Eigen::Quaterniond q(worldToObject.rotation());

        autobot_msgs::msg::TagDetection msg;
        msg.header.stamp = aFrame->header.stamp;
        msg.header.frame_id = extrinsicsCfg.mWorldFrame;
        msg.label = result.type;
        msg.confidence = 1.0f;
        msg.pose.position.x = p.x();
        msg.pose.position.y = p.y();
        msg.pose.position.z = p.z();
        msg.pose.orientation.x = q.x();
        msg.pose.orientation.y = q.y();
        msg.pose.orientation.z = q.z();
        msg.pose.orientation.w = q.w();

        RosTopicManager::getInstance()->publishMessage(kDetectionsTopic, msg);
    }
}

void TagDetectionHandler::onGetCharucoBoardPose(
    const std::shared_ptr<autobot_msgs::srv::GetCharucoBoardPose::Request> aRequest,
    std::shared_ptr<autobot_msgs::srv::GetCharucoBoardPose::Response> aResponse)
{
    if(!mCharucoBoardDetector->hasBoard(aRequest->board_name))
    {
        aResponse->success = false;
        aResponse->message = "No ChArUco board configured with name '" + aRequest->board_name + "'";
        LOGW << aResponse->message;
        return;
    }

    geometry_msgs::msg::PoseStamped pose;
    if(!mCharucoBoardDetector->getLatestPose(aRequest->board_name, mPoseStalenessTimeoutSec, pose))
    {
        aResponse->success = false;
        aResponse->message = "No recent detection for ChArUco board '" + aRequest->board_name + "'";
        LOGW << aResponse->message;
        return;
    }

    aResponse->success = true;
    aResponse->message = "";
    aResponse->board_pose = pose;
    LOGI << "get_charuco_board_pose('" << aRequest->board_name << "') -> pos=("
         << pose.pose.position.x << ", " << pose.pose.position.y << ", " << pose.pose.position.z << ")";
}
