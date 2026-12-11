#include <stdexcept>

#include "plog/Log.h"

#include "autobot_config/ManipConfigManager.h"

#include "autobot_manip_hardware/ManipulatorFactory.h"
#include "autobot_manip_hardware/RosManipComms.h"
#include "autobot_manip_hardware/SimManipComms.hpp"

#ifdef HAVE_DYNAMIXEL
#include "autobot_manip_hardware/DynamixelManipComms.h"
#endif

#ifdef HAVE_REBOT
#include "autobot_manip_hardware/RebotManipComms.h"
#endif

std::shared_ptr<IManipComms> ManipulatorFactory::create()
{
    auto config = ManipConfigManager::getInstance()->getConfig();

    if("ros" == config.commsMode)
    {
        LOGW << "Using RosManipComms";
        return std::make_shared<RosManipComms>(config);
    }
#ifdef HAVE_DYNAMIXEL
    else if ("dynamixel" == config.manipType && "dynamixel" == config.commsMode)
    {
        LOGW << "Using DynamixelManipComms";
        return std::make_shared<DynamixelManipComms>(ManipConfigManager::getInstance()->getRawNode()["comms_configs"],
                                                       static_cast<int>(config.manipulator.jointNames.size()));
    }
#endif
#ifdef HAVE_REBOT
    else if ("rebot" == config.manipType && "rebot" == config.commsMode)
    {
        LOGW << "Using RebotManipComms";
        return std::make_shared<RebotManipComms>(ManipConfigManager::getInstance()->getRawNode()["comms_configs"],
                                                   static_cast<int>(config.manipulator.jointNames.size()));
    }
#endif
    else if("simulated" == config.commsMode)
    {
        // any manip type can use this comms type
        return std::make_shared<SimManipComms>(config.manipulator.jointNames,
                                                 config.gripper ? config.gripper->jointNames : std::vector<std::string>{});
    }
    else if ("dynamixel" == config.commsMode || "rebot" == config.commsMode)
    {
        throw std::runtime_error("comms mode '" + config.commsMode +
                                  "' was selected but autobot_manip_hardware was not built with support for it");
    }
    else
    {
        throw std::runtime_error("Manip type '" + config.manipType + "' / comms mode '" +
                                  config.commsMode + "' not supported");
    }
}
