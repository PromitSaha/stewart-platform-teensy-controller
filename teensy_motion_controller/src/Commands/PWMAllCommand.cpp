#include "PWMAllCommand.h"

#include "../Config.h"
#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/ArgumentParser.h"

PWMAllCommand::PWMAllCommand(MotionController& motionController)
    : motionController_(motionController)
{
}

const char* PWMAllCommand::name() const
{
    return "PWMALL";
}

void PWMAllCommand::execute(const Packet& packet)
{
    ArgumentParser parser(packet.arguments);
    int pwm = 0;

    if (!parser.getInt(pwm) || pwm < -255 || pwm > 255)
    {
        Response::error("Invalid PWM");
        return;
    }

    char extraArgument[2];
    if (parser.getString(extraArgument, sizeof(extraArgument)))
    {
        Response::error("Invalid PWM");
        return;
    }

    // Validate every actuator before enabling manual mode on any of them.
    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        if (!ACTUATOR_CONFIGS[i].configured)
        {
            Response::error("Actuator not configured");
            return;
        }
    }

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        if (!motionController_.setManualPWM(i + 1, pwm))
        {
            motionController_.stopAll();
            Response::error("PWM failed");
            return;
        }
    }

    Response::ok();
}
