#pragma once

#include <chrono>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/header.hpp>

#include "autobot_config/PercepConfigurations.h"

// Configurable ChArUco board detection for hand-eye calibration. Unlike
// MarkerBoardDetector's hardcoded-dictionary marker boards, each configured
// ChArUco board has its own independently configurable dictionary and
// dimensions. Detected poses are camera frame (no tf2 composition - that's
// what a calibration routine actually needs), cached by board name so
// TagDetectionHandler's GetCharucoBoardPose service can serve the latest
// one on demand.
class CharucoBoardDetector
{
public:
    explicit CharucoBoardDetector(const std::vector<CharucoBoardConfig>& aBoardConfigs);

    // Runs detectBoard + solvePnP for every configured board against
    // aFrame, updating the cached pose for each board that resolved.
    // aHeader's frame_id/stamp become the cached PoseStamped's.
    void detect(const cv::Mat& aFrame, const cv::Mat& aCameraMatrix, const cv::Mat& aDistCoeffs,
                const std_msgs::msg::Header& aHeader);

    bool hasBoard(const std::string& aBoardName) const;

    // False if aBoardName isn't configured, or nothing has been detected
    // for it within aMaxAgeSec of now.
    bool getLatestPose(const std::string& aBoardName, double aMaxAgeSec,
                        geometry_msgs::msg::PoseStamped& aPoseOut);

private:
    struct BoardEntry
    {
        std::string name;
        cv::aruco::CharucoBoard board;
        cv::aruco::CharucoDetector detector;
        std::chrono::steady_clock::time_point lastLogTime{};  // throttles per-frame diagnostic logging
    };

    struct CachedPose
    {
        geometry_msgs::msg::PoseStamped pose;
        std::chrono::steady_clock::time_point detectedAt;
    };

    std::vector<BoardEntry> mBoards;

    std::mutex mPoseMutex;
    std::map<std::string, CachedPose> mLatestPoses;
};
