#ifndef HAND_EYE_CALIBRATION_STATE_MACHINE_H
#define HAND_EYE_CALIBRATION_STATE_MACHINE_H

#include <chrono>
#include <functional>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

#include "autobot_config/ManipConfigManager.h"
#include "autobot_msgs/msg/manipulator_state.hpp"

// Orchestrates one hand-eye calibration run: sample a random ChArUco-board
// pose in front of the camera -> solve calibration-chain IK for it -> move
// the arm -> read the board's pose back from the camera -> repeat for
// num_samples -> run cv::calibrateHandEye. the owning CalibrationHandler 
// does all the actual ROS service/topic work and feeds this class plain data.
class HandEyeCalibrationStateMachine
{
public:
    enum class State
    {
        IDLE,
        SAMPLING_POSE,
        SOLVING_IK,
        MOVING,
        ACQUIRING_TARGET,
        COMPUTING,
        SUCCEEDED,
        FAILED
    };

    // fx/fy/cx/cy in pixels, matching sensor_msgs/CameraInfo's K matrix.
    struct CameraIntrinsics
    {
        double fx{0}, fy{0}, cx{0}, cy{0};
        int width{0}, height{0};
    };

    // Blocking calls into autobot_manip_planner's manip/solve_cal_ik and
    // autobot_tag_detection's tag_detection/get_charuco_board_pose - the
    // handler owns the actual rclcpp clients, this just gets a synchronous
    // function to call from tick().
    using SolveCalIkFn = std::function<bool(const geometry_msgs::msg::Pose& aBoardPoseWorld,
                                             std::vector<double>& aJointsOut, std::string& aMessageOut)>;
    using JointWaypointFn = std::function<void(const std::vector<double>& aPositions)>;
    using GetBoardPoseFn = std::function<bool(geometry_msgs::msg::Pose& aBoardPoseCameraOut, std::string& aMessageOut)>;

    // Eye-to-hand cv::calibrateHandEye wrapper, implemented by the handler
    // (keeps OpenCV out of this class). Pairs are passed un-inverted
    // (gripper pose in world frame, board pose in camera frame) - the
    // eye-to-hand "invert the gripper poses" trick happens inside this
    // injected function, not here.
    using ComputeHandEyeFn = std::function<bool(const std::vector<geometry_msgs::msg::Pose>& aGripperPosesWorld,
                                                 const std::vector<geometry_msgs::msg::Pose>& aBoardPosesCamera,
                                                 geometry_msgs::msg::Pose& aCameraToWorldOut, std::string& aMessageOut)>;

    HandEyeCalibrationStateMachine(const ManipConfigManager::ExecutorConfig& aExecutorConfig,
                                    SolveCalIkFn aSolveCalIkFn,
                                    JointWaypointFn aJointWaypointFn,
                                    GetBoardPoseFn aGetBoardPoseFn,
                                    ComputeHandEyeFn aComputeHandEyeFn);

    // Resets sample accumulation and begins a new run. Call only when
    // !isRunning().
    void start(int aNumSamples);

    // Forces the run to FAILED immediately (e.g. on action cancel).
    void abort(const std::string& aReason);

    void setLatestArmState(const autobot_msgs::msg::ManipulatorState& aState);
    void setLatestTaskPoseWorld(const geometry_msgs::msg::Pose& aPose);
    void setCameraIntrinsics(const CameraIntrinsics& aIntrinsics);
    void setCameraExtrinsicsPriorWorld(const geometry_msgs::msg::Pose& aCameraPoseWorld);

    // Advances the state machine by one step. Returns true if the state
    // changed this call (so the handler knows to publish action feedback).
    bool tick();

    State state() const { return mState; }
    bool isRunning() const;
    int currentSample() const { return static_cast<int>(mGripperPosesWorld.size()); }
    int totalSamples() const { return mTotalSamples; }
    const std::string& message() const { return mMessage; }
    const geometry_msgs::msg::Pose& latestBoardPoseCameraFrame() const { return mLatestBoardPoseCamera; }
    const geometry_msgs::msg::Pose& cameraToWorldResult() const { return mCameraToWorldResult; }

private:
    void setState(State aState);

    // Samples a random board pose in world frame within the camera's view
    // frustum (unproject a random pixel + depth through mIntrinsics/
    // mCameraPoseWorld), oriented so its local Z axis - which, per OpenCV's
    // board-pose convention, points away from the camera through the board
    // and into the wrist mount, NOT out at the camera - points roughly away
    // from the camera, so the board's actual front face ends up facing it.
    // Perturbed by up to +-45 degrees independently about each of the two
    // tilt axes (an unconstrained roll about the normal itself is also
    // applied, since that doesn't affect visibility). Bounded retry loop
    // against degenerate camera configs - returns false (exceedingly
    // unlikely) if none of mMaxSampleAttempts tries produce a valid frame.
    bool sampleBoardPoseWorld(geometry_msgs::msg::Pose& aPoseOut);

    // True if every measured joint position is within (jointTolerance *
    // inflatedToleranceFactor) of mPendingJoints. Timeout fallback only,
    // mirrors PickExecutorStateMachine::withinInflatedTolerance. Caller must
    // already hold mArmStateMutex.
    bool withinInflatedTolerance() const;

    ManipConfigManager::ExecutorConfig mExecutorConfig;
    SolveCalIkFn mSolveCalIkFn;
    JointWaypointFn mJointWaypointFn;
    GetBoardPoseFn mGetBoardPoseFn;
    ComputeHandEyeFn mComputeHandEyeFn;

    State mState{State::IDLE};
    std::string mMessage;
    int mTotalSamples{0};

    std::vector<double> mPendingJoints;
    geometry_msgs::msg::Pose mPendingBoardPoseWorld;
    std::chrono::steady_clock::time_point mDispatchTime;

    int mResampleAttempts{0};
    int mAcquireRetries{0};
    static constexpr int kMaxResampleAttempts{50};
    static constexpr int kMaxAcquireRetries{5};
    static constexpr double kTiltLimitRad{0.7853981633974483};  // 45 deg
    static constexpr double kSampleMinDepthM{0.3};
    static constexpr double kSampleMaxDepthM{0.9};
    static constexpr double kPixelMarginFrac{0.1};  // keep sampled pixels this far from image edges

    // (gripper pose in world, board pose in camera) pairs accumulated so far.
    std::vector<geometry_msgs::msg::Pose> mGripperPosesWorld;
    std::vector<geometry_msgs::msg::Pose> mBoardPosesCamera;
    geometry_msgs::msg::Pose mLatestBoardPoseCamera;
    geometry_msgs::msg::Pose mCameraToWorldResult;

    CameraIntrinsics mIntrinsics;
    geometry_msgs::msg::Pose mCameraPoseWorld;
    bool mHaveCameraInfo{false};

    std::mt19937 mRng{std::random_device{}()};

    std::mutex mArmStateMutex;
    autobot_msgs::msg::ManipulatorState mLatestArmState;
    bool mHasArmState{false};

    std::mutex mTaskPoseMutex;
    geometry_msgs::msg::Pose mLatestTaskPoseWorld;
    bool mHasTaskPose{false};
};
#endif  // HAND_EYE_CALIBRATION_STATE_MACHINE_H
