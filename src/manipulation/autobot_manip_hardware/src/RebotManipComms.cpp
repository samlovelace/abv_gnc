#include "plog/Log.h"

#include "autobot_common/RateController.hpp"
#include "autobot_manip_hardware/RebotManipComms.h"

using namespace motorbridge;

RebotManipComms::RebotManipComms(const YAML::Node& aCommsConfig, int aNumArmJoints) :
    mNumArmJoints(aNumArmJoints)
{
    mDeviceName = aCommsConfig["device_name"].as<std::string>();
    mBaudRate   = aCommsConfig["baud_rate"].as<uint32_t>();
    mCommsRate  = aCommsConfig["comms_rate"].as<int>();
    mVelLimit   = aCommsConfig["vel_limit"].as<float>();

    std::vector<int> ids      = aCommsConfig["motor_ids"].as<std::vector<int>>();
    std::vector<int> fbIds    = aCommsConfig["feedback_ids"].as<std::vector<int>>();
    mModels                   = aCommsConfig["models"].as<std::vector<std::string>>();

    for (size_t i = 0; i < ids.size(); i++)
    {
        mMotorIds.push_back(static_cast<uint16_t>(ids[i]));
        mFeedbackIds.push_back(static_cast<uint16_t>(fbIds[i]));
    }
}

RebotManipComms::~RebotManipComms()
{
    mRunning.store(false);
    if (mCommsThread.joinable())
    {
        mCommsThread.join();
    }

    if (mController)
    {
        try
        {
            mController->disable_all();
            mController->close_bus();
        }
        catch (const MotorBridgeError& e)
        {
            LOGW << "RebotManipComms shutdown: " << e.what();
        }
    }
}

bool RebotManipComms::init()
{
    try
    {
        mController.emplace(Controller::from_dm_serial(mDeviceName, mBaudRate));

        for (size_t i = 0; i < mMotorIds.size(); i++)
        {
            mMotors.push_back(mController->add_damiao_motor(mMotorIds[i], mFeedbackIds[i], mModels[i]));
            mMotors.back().enable();
            mMotors.back().ensure_mode(Mode::POS_VEL);
        }
    }
    catch (const MotorBridgeError& e)
    {
        throw std::runtime_error(std::string("Failed to initialize RebotManipComms: ") + e.what());
    }

    mJointCommand.resize(mMotors.size());
    KDL::SetToZero(mJointCommand);

    mJointPositions.resize(mMotors.size());
    mJointVelocities.resize(mMotors.size());
    KDL::SetToZero(mJointPositions);
    KDL::SetToZero(mJointVelocities);

    mCommsThread = std::thread(&RebotManipComms::commsLoop, this);

    return true;
}

void RebotManipComms::commsLoop()
{
    RateController rate(mCommsRate);
    mRunning.store(true);

    while (mRunning)
    {
        rate.start();

        KDL::JntArray cmd = getLatestJointCommand();

        try
        {
            mController->poll_feedback_once();

            for (size_t i = 0; i < mMotors.size(); i++)
            {
                mMotors[i].send_pos_vel(static_cast<float>(cmd(i)), mVelLimit);
            }

            KDL::JntArray pos(mMotors.size()), vel(mMotors.size());
            for (size_t i = 0; i < mMotors.size(); i++)
            {
                if (auto state = mMotors[i].get_state())
                {
                    pos(i) = state->pos;
                    vel(i) = state->vel;
                }
                else
                {
                    LOGW << "No feedback yet for motor id " << mMotorIds[i];
                }
            }
            setLatestJointState(pos, vel);
        }
        catch (const MotorBridgeError& e)
        {
            LOGE << "RebotManipComms comms loop: " << e.what();
        }

        rate.block();
    }
}

KDL::JntArray RebotManipComms::getJointPositions()
{
    std::lock_guard<std::mutex> lock(mStateMutex);
    KDL::JntArray armPos(mNumArmJoints);
    for (int i = 0; i < mNumArmJoints; i++)
    {
        armPos(i) = mJointPositions(i);
    }
    return armPos;
}

KDL::JntArray RebotManipComms::getJointVelocities()
{
    std::lock_guard<std::mutex> lock(mStateMutex);
    KDL::JntArray armVel(mNumArmJoints);
    for (int i = 0; i < mNumArmJoints; i++)
    {
        armVel(i) = mJointVelocities(i);
    }
    return armVel;
}

KDL::JntArray RebotManipComms::getGripperPositions()
{
    std::lock_guard<std::mutex> lock(mStateMutex);
    const int numGripperJoints = static_cast<int>(mMotors.size()) - mNumArmJoints;
    KDL::JntArray gripperPos(numGripperJoints);
    for (int i = 0; i < numGripperJoints; i++)
    {
        gripperPos(i) = mJointPositions(mNumArmJoints + i);
    }
    return gripperPos;
}

KDL::JntArray RebotManipComms::getGripperVelocities()
{
    std::lock_guard<std::mutex> lock(mStateMutex);
    const int numGripperJoints = static_cast<int>(mMotors.size()) - mNumArmJoints;
    KDL::JntArray gripperVel(numGripperJoints);
    for (int i = 0; i < numGripperJoints; i++)
    {
        gripperVel(i) = mJointVelocities(mNumArmJoints + i);
    }
    return gripperVel;
}

void RebotManipComms::sendJointCommand(const KDL::JntArray& aCmd)
{
    setLatestJointCommand(aCmd, 0, mNumArmJoints);
}

void RebotManipComms::sendGripperCommand(const KDL::JntArray& aCmd)
{
    const int numGripperJoints = static_cast<int>(mMotors.size()) - mNumArmJoints;
    setLatestJointCommand(aCmd, mNumArmJoints, numGripperJoints);
}

void RebotManipComms::setLatestJointCommand(const KDL::JntArray& aCmd, int aStartIdx, int aCount)
{
    std::lock_guard<std::mutex> lock(mCmdMutex);
    for (int i = 0; i < aCount && i < static_cast<int>(aCmd.rows()); i++)
    {
        mJointCommand(aStartIdx + i) = aCmd(i);
    }
}

KDL::JntArray RebotManipComms::getLatestJointCommand()
{
    std::lock_guard<std::mutex> lock(mCmdMutex);
    return mJointCommand;
}

void RebotManipComms::setLatestJointState(const KDL::JntArray& aJntPos, const KDL::JntArray& aJntVel)
{
    std::lock_guard<std::mutex> lock(mStateMutex);
    mJointPositions = aJntPos;
    mJointVelocities = aJntVel;
}
