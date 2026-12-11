#ifndef REBOTMANIPCOMMS_H
#define REBOTMANIPCOMMS_H

#include <thread>
#include <mutex>
#include <atomic>
#include <vector>
#include <chrono>
#include <optional>

#include <yaml-cpp/yaml.h>

#include "autobot_manip_hardware/IManipComms.hpp"
#include "autobot_manip_hardware/motorbridge/motor_bridge.hpp"

class RebotManipComms : public IManipComms
{
public:
    // aNumArmJoints splits the configured motor list (comms_configs.motor_ids,
    // arm-first) into an arm slice [0, aNumArmJoints) and a gripper slice
    // [aNumArmJoints, motor_ids.size()) — both ride the same CAN bus/thread,
    // this is only the addressing split (mirrors DynamixelManipComms).
    RebotManipComms(const YAML::Node& aCommsConfig, int aNumArmJoints);
    ~RebotManipComms() override;

    bool init() override;
    KDL::JntArray getJointPositions() override;
    KDL::JntArray getJointVelocities() override;
    void sendJointCommand(const KDL::JntArray& aCmd) override;

    KDL::JntArray getGripperPositions() override;
    KDL::JntArray getGripperVelocities() override;
    void sendGripperCommand(const KDL::JntArray& aCmd) override;

private:
    void commsLoop();

    void setLatestJointCommand(const KDL::JntArray& aCmd, int aStartIdx, int aCount);
    KDL::JntArray getLatestJointCommand();

    void setLatestJointState(const KDL::JntArray& aJntPos, const KDL::JntArray& aJntVel);

private:
    std::string mDeviceName;
    uint32_t    mBaudRate;
    int         mCommsRate;
    float       mVelLimit;
    int         mNumArmJoints;

    std::vector<uint16_t>    mMotorIds;
    std::vector<uint16_t>    mFeedbackIds;
    std::vector<std::string> mModels;

    std::optional<motorbridge::Controller> mController;
    std::vector<motorbridge::Motor>        mMotors;

    std::thread       mCommsThread;
    std::atomic<bool> mRunning{false};

    std::mutex     mCmdMutex;
    KDL::JntArray  mJointCommand;

    std::mutex     mStateMutex;
    KDL::JntArray  mJointPositions;
    KDL::JntArray  mJointVelocities;
};
#endif //REBOTMANIPCOMMS_H
