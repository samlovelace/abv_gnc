#pragma once

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_board.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

#include "autobot_config/PercepConfigurations.h"

// Ported as-is from iris_aruco_detector's ArucoBoardDetector: every
// configured marker board ("known object") is loaded eagerly from its own
// YAML (marker IDs + explicit 3D corner points in the board's own frame) -
// a parse failure for one board logs and is skipped, not fatal for the
// rest. All boards share one hardcoded DICT_APRILTAG_36h11 dictionary and
// are detected once per frame.
class MarkerBoardDetector
{
public:
    struct Result
    {
        std::string type;
        cv::Vec3d rvec, tvec;  // pose in camera frame
    };

    explicit MarkerBoardDetector(const std::vector<MarkerBoardConfig>& aBoardConfigs);

    // Runs detectMarkers once against aFrame, then per configured board:
    // refineDetectedMarkers + estimatePoseBoard. Returns one Result per
    // board whose pose resolved (boards with no markers visible are
    // omitted, not an error).
    std::vector<Result> detect(const cv::Mat& aFrame, const cv::Mat& aCameraMatrix, const cv::Mat& aDistCoeffs);

private:
    struct BoardEntry
    {
        std::string type;
        std::shared_ptr<cv::aruco::Board> board;
    };

    bool parseBoardFile(const MarkerBoardConfig& aConfig);

    cv::aruco::Dictionary mDictionary;
    cv::aruco::ArucoDetector mDetector;
    std::vector<BoardEntry> mBoards;
};
