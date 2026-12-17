#include <cstdio>
#include "autobot_common/RosTopicManager.h"
#include "autobot_common/DataLogger.h"
#include "autobot_common/SignalHandler.hpp"
#include "autobot_config/CommonConfigManager.h"
#include "autobot_config/ManipConfigManager.h"
#include "autobot_config/PercepConfigManager.h"
#include "autobot_common/HeartbeatPublisher.h"
#include "autobot_calibration/CalibrationHandler.h"

int main()
{
    std::signal(SIGINT, signalHandler);

    const std::string name = "calibration";

    DataLogger::get().createMainLog(name);
    CommonConfigManager::getInstance()->loadConfiguration();
    ManipConfigManager::getInstance()->loadConfig();
    PercepConfigManager::getInstance()->loadConfiguration();

    rclcpp::init(0, nullptr);
    RosTopicManager::getInstance(name);
    RosTopicManager::getInstance()->spinNode();
    HeartbeatPublisher heartbeat(name);

    CalibrationHandler calibrationHandler;

    while(rclcpp::ok())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }

    rclcpp::shutdown();
}
