#include "StopCommand.h"

#include "../Motion/MotionController.h"
#include "../Response.h"

StopCommand::StopCommand(MotionController& motionController)
    : motionController_(motionController)
{
}

const char* StopCommand::name() const
{
    return "STOP";
}

void StopCommand::execute(const Packet&)
{
    motionController_.stopAll();
    Response::ok();
}
