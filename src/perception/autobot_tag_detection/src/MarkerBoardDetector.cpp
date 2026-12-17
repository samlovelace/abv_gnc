#include "autobot_tag_detection/MarkerBoardDetector.hpp"

#include <opencv2/aruco.hpp>
#include <plog/Log.h>
#include <yaml-cpp/yaml.h>

MarkerBoardDetector::MarkerBoardDetector(const std::vector<MarkerBoardConfig>& aBoardConfigs)
    : mDictionary(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11)),
      mDetector(mDictionary, cv::aruco::DetectorParameters())
{
    for(const auto& config : aBoardConfigs)
    {
        if(!parseBoardFile(config))
        {
            LOGE << "Failed to parse marker board file at " << config.mFile;
        }
    }
}

bool MarkerBoardDetector::parseBoardFile(const MarkerBoardConfig& aConfig)
{
    // every configured board is loaded eagerly, so one bad/missing board
    // file must not take down detection for every other correctly
    // configured board
    try
    {
        YAML::Node boardConfig = YAML::LoadFile(aConfig.mFile);
        std::vector<std::vector<cv::Point3f>> objPoints;
        std::vector<int> ids;

        for(const auto& tag : boardConfig["tags"])
        {
            ids.push_back(tag["id"].as<int>());

            std::vector<cv::Point3f> corners;
            for(const auto& cornerLoc : tag["corners"])
            {
                auto xyz = cornerLoc.as<std::vector<float>>();
                corners.emplace_back(xyz[0], xyz[1], xyz[2]);
            }
            objPoints.push_back(corners);
        }

        auto board = std::make_shared<cv::aruco::Board>(objPoints, mDictionary, ids);
        mBoards.push_back({aConfig.mType, board});

        LOGI << "Loaded marker board '" << aConfig.mType << "' from " << aConfig.mFile;
        return true;
    }
    catch(const YAML::Exception& e)
    {
        LOGE << "Failed to parse board file '" << aConfig.mFile << "' for board '"
             << aConfig.mType << "': " << e.what();
        return false;
    }
}

std::vector<MarkerBoardDetector::Result> MarkerBoardDetector::detect(const cv::Mat& aFrame, 
                                                                     const cv::Mat& aCameraMatrix, 
                                                                     const cv::Mat& aDistCoeffs)
{
    std::vector<Result> results;

    std::vector<int> markerIds;
    std::vector<std::vector<cv::Point2f>> markerCorners, rejected;
    mDetector.detectMarkers(aFrame, markerCorners, markerIds, rejected);

    if(markerIds.empty())
    {
        return results;
    }

    // each board gets its own copy so refineDetectedMarkers (which is
    // board-specific - it pulls rejected candidates into a board's own ID
    // set) doesn't let one board's refinement affect another's
    for(const auto& boardEntry : mBoards)
    {
        std::vector<int> ids = markerIds;
        std::vector<std::vector<cv::Point2f>> corners = markerCorners;
        std::vector<std::vector<cv::Point2f>> rejectedForBoard = rejected;
        cv::Vec3d rvec, tvec;

        cv::aruco::refineDetectedMarkers(aFrame, boardEntry.board, corners, ids,
                                         rejectedForBoard, aCameraMatrix, aDistCoeffs);

        int markersDetected = cv::aruco::estimatePoseBoard(corners, ids, boardEntry.board,
                                                            aCameraMatrix, aDistCoeffs, rvec, tvec);

        if(markersDetected > 0)
        {
            results.push_back({boardEntry.type, rvec, tvec});
        }
    }

    return results;
}
