#include "autobot_tag_detection/CharucoBoardDetector.hpp"

#include <stdexcept>
#include <unordered_map>

#include <eigen3/Eigen/Dense>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <plog/Log.h>

namespace {

cv::aruco::PredefinedDictionaryType resolveDictionary(const std::string& aName)
{
    static const std::unordered_map<std::string, cv::aruco::PredefinedDictionaryType> kDictionaries = {
        {"DICT_4X4_50", cv::aruco::DICT_4X4_50},     {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
        {"DICT_4X4_250", cv::aruco::DICT_4X4_250},   {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
        {"DICT_5X5_50", cv::aruco::DICT_5X5_50},     {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
        {"DICT_5X5_250", cv::aruco::DICT_5X5_250},   {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
        {"DICT_6X6_50", cv::aruco::DICT_6X6_50},     {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
        {"DICT_6X6_250", cv::aruco::DICT_6X6_250},   {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
        {"DICT_7X7_50", cv::aruco::DICT_7X7_50},     {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
        {"DICT_7X7_250", cv::aruco::DICT_7X7_250},   {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
        {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
        {"DICT_APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5},
        {"DICT_APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
        {"DICT_APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10},
        {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11},
    };

    auto it = kDictionaries.find(aName);
    if(it == kDictionaries.end())
    {
        throw std::invalid_argument("Unknown ArUco dictionary: " + aName);
    }
    return it->second;
}

geometry_msgs::msg::Pose rvecTvecToPoseMsg(const cv::Vec3d& aRvec, const cv::Vec3d& aTvec)
{
    cv::Mat rot3x3;
    cv::Rodrigues(aRvec, rot3x3);

    Eigen::Matrix3d r;
    for(int row = 0; row < 3; ++row)
    {
        for(int col = 0; col < 3; ++col)
        {
            r(row, col) = rot3x3.at<double>(row, col);
        }
    }
    const Eigen::Quaterniond q(r);

    geometry_msgs::msg::Pose pose;
    pose.position.x = aTvec[0];
    pose.position.y = aTvec[1];
    pose.position.z = aTvec[2];
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    return pose;
}

}  // namespace

CharucoBoardDetector::CharucoBoardDetector(const std::vector<CharucoBoardConfig>& aBoardConfigs)
{
    for(const auto& config : aBoardConfigs)
    {
        try
        {
            cv::aruco::Dictionary dictionary = cv::aruco::getPredefinedDictionary(resolveDictionary(config.mDictionary));

            cv::aruco::CharucoBoard board(cv::Size(config.mSquaresX, config.mSquaresY),
                                           static_cast<float>(config.mSquareLengthM),
                                           static_cast<float>(config.mMarkerLengthM),
                                           dictionary);

            cv::aruco::DetectorParameters detectorParams;
            detectorParams.minMarkerPerimeterRate = 0.01;
            detectorParams.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;

            detectorParams.adaptiveThreshWinSizeMin = 3;
            detectorParams.adaptiveThreshWinSizeMax = 15;
            detectorParams.adaptiveThreshWinSizeStep = 6;

            cv::aruco::CharucoDetector detector(board, cv::aruco::CharucoParameters(), detectorParams);

            mBoards.push_back({config.mName, board, detector});
            LOGI << "Loaded ChArUco board '" << config.mName << "' (" << config.mSquaresX << "x"
                 << config.mSquaresY << ", dict=" << config.mDictionary << ")";
        }
        catch(const std::exception& e)
        {
            LOGE << "Failed to configure ChArUco board '" << config.mName << "': " << e.what();
        }
    }
}

void CharucoBoardDetector::detect(const cv::Mat& aFrame, const cv::Mat& aCameraMatrix,
                                   const cv::Mat& aDistCoeffs, const std_msgs::msg::Header& aHeader)
{
    for(auto& boardEntry : mBoards)
    {
        std::vector<int> charucoIds;
        std::vector<cv::Point2f> charucoCorners;
        std::vector<std::vector<cv::Point2f>> markerCorners;
        std::vector<int> markerIds;

        const auto detectStart = std::chrono::steady_clock::now();
        boardEntry.detector.detectBoard(aFrame, charucoCorners, charucoIds, markerCorners, markerIds);
        const double detectMs =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - detectStart).count();

        const auto now = std::chrono::steady_clock::now();
        if(now - boardEntry.lastLogTime > std::chrono::seconds(1))
        {
            boardEntry.lastLogTime = now;
            LOGD << "ChArUco board '" << boardEntry.name << "': " << markerIds.size() << " ArUco markers, "
                 << charucoIds.size() << " charuco corners detected (detectBoard took " << detectMs << " ms)";
        }

        if(charucoIds.size() < 6)
        {
            continue;
        }

        std::vector<cv::Point3f> objPoints;
        std::vector<cv::Point2f> imgPoints;
        boardEntry.board.matchImagePoints(charucoCorners, charucoIds, objPoints, imgPoints);

        if(objPoints.empty())
        {
            continue;
        }

        cv::Vec3d rvec, tvec;
        bool solved = false;
        try
        {
            solved = cv::solvePnP(objPoints, imgPoints, aCameraMatrix, aDistCoeffs, rvec, tvec);
        }
        catch(const cv::Exception& e)
        {
            LOGW << "solvePnP threw for ChArUco board '" << boardEntry.name << "': " << e.what();
            continue;
        }

        if(!solved)
        {
            LOGW << "solvePnP failed for ChArUco board '" << boardEntry.name << "'";
            continue;
        }

        geometry_msgs::msg::PoseStamped poseStamped;
        poseStamped.header = aHeader;
        poseStamped.pose = rvecTvecToPoseMsg(rvec, tvec);

        std::lock_guard<std::mutex> lock(mPoseMutex);
        mLatestPoses[boardEntry.name] = {poseStamped, std::chrono::steady_clock::now()};
    }
}

bool CharucoBoardDetector::hasBoard(const std::string& aBoardName) const
{
    for(const auto& boardEntry : mBoards)
    {
        if(boardEntry.name == aBoardName)
        {
            return true;
        }
    }
    return false;
}

bool CharucoBoardDetector::getLatestPose(const std::string& aBoardName, double aMaxAgeSec,
                                          geometry_msgs::msg::PoseStamped& aPoseOut)
{
    std::lock_guard<std::mutex> lock(mPoseMutex);
    auto it = mLatestPoses.find(aBoardName);
    if(it == mLatestPoses.end())
    {
        return false;
    }

    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - it->second.detectedAt).count();
    if(age > aMaxAgeSec)
    {
        return false;
    }

    aPoseOut = it->second.pose;
    return true;
}
