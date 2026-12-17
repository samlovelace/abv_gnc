#include "autobot_calibration/HandEyeCalibrationStateMachine.h"

#include <cmath>

#include <plog/Log.h>
#include <Eigen/Geometry>

#include "autobot_msgs/msg/manipulator_state.hpp"

HandEyeCalibrationStateMachine::HandEyeCalibrationStateMachine(const ManipConfigManager::ExecutorConfig& aExecutorConfig,
                                                                 SolveCalIkFn aSolveCalIkFn,
                                                                 JointWaypointFn aJointWaypointFn,
                                                                 GetBoardPoseFn aGetBoardPoseFn,
                                                                 ComputeHandEyeFn aComputeHandEyeFn)
    : mExecutorConfig(aExecutorConfig), mSolveCalIkFn(std::move(aSolveCalIkFn)),
      mJointWaypointFn(std::move(aJointWaypointFn)), mGetBoardPoseFn(std::move(aGetBoardPoseFn)),
      mComputeHandEyeFn(std::move(aComputeHandEyeFn))
{
}

bool HandEyeCalibrationStateMachine::isRunning() const
{
    return mState != State::IDLE && mState != State::SUCCEEDED && mState != State::FAILED;
}

void HandEyeCalibrationStateMachine::start(int aNumSamples)
{
    mTotalSamples = aNumSamples;
    mMessage.clear();
    mResampleAttempts = 0;
    mAcquireRetries = 0;
    mGripperPosesWorld.clear();
    mBoardPosesCamera.clear();
    mLatestBoardPoseCamera = geometry_msgs::msg::Pose();
    mCameraToWorldResult = geometry_msgs::msg::Pose();
    setState(State::SAMPLING_POSE);
}

void HandEyeCalibrationStateMachine::abort(const std::string& aReason)
{
    mMessage = aReason;
    setState(State::FAILED);
}

void HandEyeCalibrationStateMachine::setLatestArmState(const autobot_msgs::msg::ManipulatorState& aState)
{
    std::lock_guard<std::mutex> lk(mArmStateMutex);
    mLatestArmState = aState;
    mHasArmState = true;
}

void HandEyeCalibrationStateMachine::setLatestTaskPoseWorld(const geometry_msgs::msg::Pose& aPose)
{
    std::lock_guard<std::mutex> lk(mTaskPoseMutex);
    mLatestTaskPoseWorld = aPose;
    mHasTaskPose = true;
}

void HandEyeCalibrationStateMachine::setCameraIntrinsics(const CameraIntrinsics& aIntrinsics)
{
    mIntrinsics = aIntrinsics;
    mHaveCameraInfo = true;
}

void HandEyeCalibrationStateMachine::setCameraExtrinsicsPriorWorld(const geometry_msgs::msg::Pose& aCameraPoseWorld)
{
    mCameraPoseWorld = aCameraPoseWorld;
}

namespace {
const char* stateName(HandEyeCalibrationStateMachine::State aState)
{
    using State = HandEyeCalibrationStateMachine::State;
    switch (aState)
    {
        case State::IDLE: return "IDLE";
        case State::SAMPLING_POSE: return "SAMPLING_POSE";
        case State::SOLVING_IK: return "SOLVING_IK";
        case State::MOVING: return "MOVING";
        case State::ACQUIRING_TARGET: return "ACQUIRING_TARGET";
        case State::COMPUTING: return "COMPUTING";
        case State::SUCCEEDED: return "SUCCEEDED";
        case State::FAILED: return "FAILED";
    }
    return "UNKNOWN";
}
}  // namespace

void HandEyeCalibrationStateMachine::setState(State aState)
{
    if (aState != mState)
    {
        LOGD << "calibration state: " << stateName(mState) << " -> " << stateName(aState)
             << " (sample " << currentSample() << "/" << mTotalSamples << ")";
    }
    mState = aState;
}

bool HandEyeCalibrationStateMachine::withinInflatedTolerance() const
{
    if (!mHasArmState || mLatestArmState.position.size() != mPendingJoints.size())
    {
        return false;
    }

    const double inflatedTol = mExecutorConfig.jointTolerance * mExecutorConfig.inflatedToleranceFactor;
    for (size_t i = 0; i < mPendingJoints.size(); ++i)
    {
        if (std::fabs(mLatestArmState.position[i] - mPendingJoints[i]) > inflatedTol)
        {
            return false;
        }
    }
    return true;
}

bool HandEyeCalibrationStateMachine::sampleBoardPoseWorld(geometry_msgs::msg::Pose& aPoseOut)
{
    if (!mHaveCameraInfo || mIntrinsics.width <= 0 || mIntrinsics.height <= 0)
    {
        return false;
    }

    Eigen::Isometry3d cameraToWorld = Eigen::Isometry3d::Identity();
    cameraToWorld.translation() =
        Eigen::Vector3d(mCameraPoseWorld.position.x, mCameraPoseWorld.position.y, mCameraPoseWorld.position.z);
    cameraToWorld.linear() = Eigen::Quaterniond(mCameraPoseWorld.orientation.w, mCameraPoseWorld.orientation.x,
                                                  mCameraPoseWorld.orientation.y, mCameraPoseWorld.orientation.z)
                                  .toRotationMatrix();

    const double marginX = kPixelMarginFrac * mIntrinsics.width;
    const double marginY = kPixelMarginFrac * mIntrinsics.height;
    std::uniform_real_distribution<double> uDist(marginX, mIntrinsics.width - marginX);
    std::uniform_real_distribution<double> vDist(marginY, mIntrinsics.height - marginY);
    std::uniform_real_distribution<double> depthDist(kSampleMinDepthM, kSampleMaxDepthM);
    std::uniform_real_distribution<double> tiltDist(-kTiltLimitRad, kTiltLimitRad);
    std::uniform_real_distribution<double> rollDist(-M_PI, M_PI);

    for (int attempt = 0; attempt < kMaxResampleAttempts; ++attempt)
    {
        const double u = uDist(mRng);
        const double v = vDist(mRng);
        const double z = depthDist(mRng);
        const Eigen::Vector3d pointCamera((u - mIntrinsics.cx) / mIntrinsics.fx * z,
                                           (v - mIntrinsics.cy) / mIntrinsics.fy * z, z);
        const Eigen::Vector3d boardPosWorld = cameraToWorld * pointCamera;
        const Eigen::Vector3d cameraPosWorld = cameraToWorld.translation();

        // The board frame follows OpenCV's board-pose convention
        // object X points right, Y points down so Z = X x Y points INTO the
        // page - away from the camera, through the board and into the
        // wrist mount
        Eigen::Vector3d desiredZ = boardPosWorld - cameraPosWorld;
        const double desiredZNorm = desiredZ.norm();
        if (desiredZNorm < 1e-6) continue;
        desiredZ /= desiredZNorm;

        // Build an orthonormal basis with Z = desiredZ (board's front face,
        // at -Z, ends up facing the camera). Falls back to a different up
        // vector if desiredZ is nearly parallel to world-up, to avoid a
        // degenerate cross product.
        Eigen::Vector3d worldUp(0, 0, 1);
        if (std::fabs(desiredZ.dot(worldUp)) > 0.99) worldUp = Eigen::Vector3d(1, 0, 0);
        const Eigen::Vector3d xAxis = worldUp.cross(desiredZ).normalized();
        const Eigen::Vector3d yAxis = desiredZ.cross(xAxis).normalized();

        Eigen::Matrix3d baseRot;
        baseRot.col(0) = xAxis;
        baseRot.col(1) = yAxis;
        baseRot.col(2) = desiredZ;

        // Perturb: unconstrained roll about the normal (doesn't affect
        // visibility), then independently-bounded tilt about each of the
        // other two local axes - applied in local coordinates so each tilt
        // axis's own rotation never exceeds kTiltLimitRad, per the "no tilt
        // axis more than 45 degrees" requirement.
        const double roll = rollDist(mRng);
        const double tiltX = tiltDist(mRng);
        const double tiltY = tiltDist(mRng);
        const Eigen::Matrix3d perturb = (Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitZ()) *
                                          Eigen::AngleAxisd(tiltX, Eigen::Vector3d::UnitX()) *
                                          Eigen::AngleAxisd(tiltY, Eigen::Vector3d::UnitY()))
                                             .toRotationMatrix();

        const Eigen::Matrix3d finalRot = baseRot * perturb;
        const Eigen::Quaterniond q(finalRot);

        aPoseOut.position.x = boardPosWorld.x();
        aPoseOut.position.y = boardPosWorld.y();
        aPoseOut.position.z = boardPosWorld.z();
        aPoseOut.orientation.x = q.x();
        aPoseOut.orientation.y = q.y();
        aPoseOut.orientation.z = q.z();
        aPoseOut.orientation.w = q.w();
        return true;
    }

    return false;
}

bool HandEyeCalibrationStateMachine::tick()
{
    const State before = mState;

    switch (mState)
    {
        case State::IDLE:
        case State::SUCCEEDED:
        case State::FAILED:
            break;

        case State::SAMPLING_POSE:
        {
            geometry_msgs::msg::Pose pose;
            if (!sampleBoardPoseWorld(pose))
            {
                mMessage = "Failed to sample a valid board pose within the camera's view frustum";
                LOGW << mMessage;
                setState(State::FAILED);
                break;
            }
            mPendingBoardPoseWorld = pose;
            setState(State::SOLVING_IK);
            break;
        }

        case State::SOLVING_IK:
        {
            std::vector<double> joints;
            std::string ikMessage;
            if (mSolveCalIkFn(mPendingBoardPoseWorld, joints, ikMessage))
            {
                mPendingJoints = joints;
                mJointWaypointFn(joints);
                mDispatchTime = std::chrono::steady_clock::now();
                setState(State::MOVING);
            }
            else
            {
                ++mResampleAttempts;
                LOGD << "SOLVING_IK attempt " << mResampleAttempts << "/" << kMaxResampleAttempts
                     << " failed: " << ikMessage;
                if (mResampleAttempts >= kMaxResampleAttempts)
                {
                    mMessage = "Exceeded max resample attempts solving calibration IK: " + ikMessage;
                    LOGW << mMessage;
                    setState(State::FAILED);
                }
                else
                {
                    setState(State::SAMPLING_POSE);
                }
            }
            break;
        }

        case State::MOVING:
        {
            bool arrived = false;
            {
                std::lock_guard<std::mutex> lk(mArmStateMutex);
                arrived = mHasArmState && mLatestArmState.state == autobot_msgs::msg::ManipulatorState::ARRIVED;
            }

            if (arrived)
            {
                mAcquireRetries = 0;
                setState(State::ACQUIRING_TARGET);
            }
            else
            {
                const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - mDispatchTime).count();
                if (elapsed > mExecutorConfig.armArrivalTimeoutSec)
                {
                    bool acceptedByInflatedTolerance = false;
                    {
                        std::lock_guard<std::mutex> lk(mArmStateMutex);
                        acceptedByInflatedTolerance = withinInflatedTolerance();
                    }

                    if (acceptedByInflatedTolerance)
                    {
                        LOGW << "Accepted calibration waypoint via inflated joint tolerance after arrival timeout";
                        mAcquireRetries = 0;
                        setState(State::ACQUIRING_TARGET);
                    }
                    else
                    {
                        mMessage = "Timed out waiting for arm arrival";
                        LOGW << mMessage;
                        setState(State::FAILED);
                    }
                }
            }
            break;
        }

        case State::ACQUIRING_TARGET:
        {
            geometry_msgs::msg::Pose boardPoseCamera;
            std::string acquireMessage;
            if (mGetBoardPoseFn(boardPoseCamera, acquireMessage))
            {
                geometry_msgs::msg::Pose taskPose;
                bool haveTaskPose = false;
                {
                    std::lock_guard<std::mutex> lk(mTaskPoseMutex);
                    haveTaskPose = mHasTaskPose;
                    taskPose = mLatestTaskPoseWorld;
                }

                if (!haveTaskPose)
                {
                    mMessage = "No arm/hardware/state task_pose received yet";
                    LOGW << mMessage;
                    setState(State::FAILED);
                    break;
                }

                mGripperPosesWorld.push_back(taskPose);
                mBoardPosesCamera.push_back(boardPoseCamera);
                mLatestBoardPoseCamera = boardPoseCamera;

                setState(currentSample() >= mTotalSamples ? State::COMPUTING : State::SAMPLING_POSE);
            }
            else
            {
                ++mAcquireRetries;
                LOGD << "ACQUIRING_TARGET attempt " << mAcquireRetries << "/" << kMaxAcquireRetries
                     << " failed: " << acquireMessage;
                if (mAcquireRetries >= kMaxAcquireRetries)
                {
                    ++mResampleAttempts;
                    if (mResampleAttempts >= kMaxResampleAttempts)
                    {
                        mMessage = "Exceeded retries acquiring ChArUco board pose: " + acquireMessage;
                        LOGW << mMessage;
                        setState(State::FAILED);
                    }
                    else
                    {
                        LOGD << "Abandoning sample after " << kMaxAcquireRetries
                             << " failed acquire attempts (resample " << mResampleAttempts << "/"
                             << kMaxResampleAttempts << "), trying a different pose";
                        // Abandon this sample and try a different pose.
                        setState(State::SAMPLING_POSE);
                    }
                }
                // else: stay in ACQUIRING_TARGET, retry again next tick.
            }
            break;
        }

        case State::COMPUTING:
        {
            geometry_msgs::msg::Pose result;
            std::string computeMessage;
            if (mComputeHandEyeFn(mGripperPosesWorld, mBoardPosesCamera, result, computeMessage))
            {
                mCameraToWorldResult = result;
                mMessage = "ok";
                setState(State::SUCCEEDED);
            }
            else
            {
                mMessage = "Hand-eye computation failed: " + computeMessage;
                LOGW << mMessage;
                setState(State::FAILED);
            }
            break;
        }
    }

    return mState != before;
}
