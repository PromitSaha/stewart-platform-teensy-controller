#include "MoveCommand.h"

#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/ArgumentParser.h"

MoveCommand::MoveCommand(MotionController& motionController)
    : motionController(motionController)
{
}

const char* MoveCommand::name() const
{
    return "MOVE";
}

void MoveCommand::execute(const Packet& packet)
{
    ArgumentParser parser(packet.arguments);

    int actuator;
    float position;

    if (!parser.getInt(actuator))
    {
        Response::error("Missing actuator");
        return;
    }

    if (!parser.getFloat(position))
    {
        Response::error("Missing position");
        return;
    }

    if (actuator < 0 || actuator >= 6)
    {
        Response::error("Invalid actuator");
        return;
    }

    if (position < 0.0f || position > 202.0f)
    {
        Response::error("Invalid position");
        return;
    }

    if (motionController.move(actuator, position))
    {
        Response::ok();
    }
    else
    {
        Response::error("Move failed");
    }
}
