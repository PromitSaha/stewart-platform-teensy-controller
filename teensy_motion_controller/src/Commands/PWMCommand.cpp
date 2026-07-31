#include "PWMCommand.h"

#include "../Config.h"
#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/ArgumentParser.h"

PWMCommand::PWMCommand(MotionController& motionController)
    : motionController_(motionController)
{
}

const char* PWMCommand::name() const
{
    return "PWM";
}

void PWMCommand::execute(const Packet& packet)
{
    ArgumentParser parser(packet.arguments);
    int actuatorId = 0;
    int pwm = 0;

    if (!parser.getInt(actuatorId) ||
        actuatorId < 1 ||
        actuatorId > static_cast<int>(NUM_ACTUATORS))
    {
        Response::error("Invalid actuator");
        return;
    }

    if (!ACTUATOR_CONFIGS[actuatorId - 1].configured)
    {
        Response::error("Actuator not configured");
        return;
    }

    if (!parser.getInt(pwm) || pwm < -255 || pwm > 255)
    {
        Response::error("Invalid PWM");
        return;
    }

    motionController_.setManualPWM(
        static_cast<size_t>(actuatorId), pwm);
    Response::ok();
}
