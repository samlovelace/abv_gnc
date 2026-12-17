#include "autobot_config/PercepConfigManager.h"
#include "autobot_config/YamlUtil.h"
#include "autobot_config/Util.hpp"

#include <filesystem>

using namespace autobot_config::YamlUtil;

void PercepConfigManager::loadConfiguration()
{
    std::string configFilePath = util::getConfigPath("perception.yaml");
    if (!std::filesystem::exists(configFilePath))
    {
        throw std::runtime_error("Missing configuration file at " + configFilePath);
    }

    YAML::Node config = YAML::LoadFile(configFilePath);

    parseObjDetectionConfig(config["ObjDetection"]);
    parseObjSegmentationConfig(config["ObjSegmentation"]);
    parseObjRegistryConfig(config["ObjRegistry"]);
    parseCameraExtrinsicsConfig(config["CameraExtrinsics"]);
    parseTagDetectionConfig(config["TagDetection"]);
}

void PercepConfigManager::parseObjDetectionConfig(const YAML::Node& aNode)
{
    mObjDetectionConfig.mType = aNode["Type"].as<std::string>();
    mObjDetectionConfig.mModelPath = aNode["ModelPath"].as<std::string>();
    mObjDetectionConfig.mClassNames = aNode["ClassNames"].as<std::vector<std::string>>();

    mObjDetectionConfig.mInputSize = aNode["InputSize"].as<int>(640);
    mObjDetectionConfig.mConfThresh = aNode["ConfThresh"].as<double>(0.25);
    mObjDetectionConfig.mIouThresh = aNode["IouThresh"].as<double>(0.45);
    mObjDetectionConfig.mUseCuda = aNode["UseCuda"].as<bool>(false);
}

void PercepConfigManager::parseObjSegmentationConfig(const YAML::Node& aNode)
{
    mObjSegmentationConfig.mSyncSlopSec = aNode["SyncSlopSec"].as<double>(0.05);
    mObjSegmentationConfig.mMinPointsPerObject = aNode["MinPointsPerObject"].as<int>(20);
    mObjSegmentationConfig.mMaxPointsPerObject = aNode["MaxPointsPerObject"].as<int>(0);

    mObjSegmentationConfig.mMaskErosionKernelSize = aNode["MaskErosionKernelSize"].as<int>(5);
    mObjSegmentationConfig.mOutlierMeanK = aNode["OutlierMeanK"].as<int>(8);
    mObjSegmentationConfig.mOutlierStdDevMultiplier = aNode["OutlierStdDevMultiplier"].as<double>(1.0);
}

void PercepConfigManager::parseObjRegistryConfig(const YAML::Node& aNode)
{
    mObjRegistryConfig.mMatchDistanceThresholdM = aNode["MatchDistanceThresholdM"].as<double>(0.5);
    mObjRegistryConfig.mStalenessTimeoutSec = aNode["StalenessTimeoutSec"].as<double>(10.0);
    mObjRegistryConfig.mPruneRateHz = aNode["PruneRateHz"].as<double>(1.0);
}

// TagDetection: (optional top-level block) - absent entirely for a robot
// with no camera/tag detection; mTagDetectionConfig stays default-constructed
// (empty board lists) in that case.
void PercepConfigManager::parseTagDetectionConfig(const YAML::Node& aNode)
{
    if (!aNode || aNode.IsNull())
        return;

    mTagDetectionConfig.mMarkerBoards.clear();
    if (aNode["MarkerBoards"])
    {
        for (const auto& boardNode : aNode["MarkerBoards"])
        {
            MarkerBoardConfig board;
            board.mType = boardNode["type"].as<std::string>();
            board.mFile = util::getConfigPath(boardNode["file"].as<std::string>()).string();
            mTagDetectionConfig.mMarkerBoards.push_back(std::move(board));
        }
    }

    mTagDetectionConfig.mCharucoBoards.clear();
    if (aNode["CharucoBoards"])
    {
        for (const auto& boardNode : aNode["CharucoBoards"])
        {
            CharucoBoardConfig board;
            board.mName = boardNode["name"].as<std::string>();
            board.mDictionary = boardNode["dictionary"].as<std::string>();
            board.mSquaresX = boardNode["squares_x"].as<int>();
            board.mSquaresY = boardNode["squares_y"].as<int>();
            board.mSquareLengthM = boardNode["square_length_m"].as<double>();
            board.mMarkerLengthM = boardNode["marker_length_m"].as<double>();
            mTagDetectionConfig.mCharucoBoards.push_back(std::move(board));
        }
    }
}

void PercepConfigManager::parseCameraExtrinsicsConfig(const YAML::Node& aNode)
{
    mCameraExtrinsicsConfig.mCameraFrame = aNode["CameraFrame"].as<std::string>("overhead_camera");
    mCameraExtrinsicsConfig.mWorldFrame = aNode["WorldFrame"].as<std::string>("world");
    mCameraExtrinsicsConfig.mTranslationXYZ = parseVector3d(aNode["TranslationXYZ"]);

    const YAML::Node& quatNode = aNode["RotationQuaternionXYZW"];
    if (quatNode && quatNode.IsSequence() && quatNode.size() == 4)
    {
        mCameraExtrinsicsConfig.mRotationQuaternionXYZW = {
            quatNode[0].as<double>(), quatNode[1].as<double>(), quatNode[2].as<double>(), quatNode[3].as<double>()};
    }
    else
    {
        throw std::runtime_error("Invalid RotationQuaternionXYZW format in YAML.");
    }
}
