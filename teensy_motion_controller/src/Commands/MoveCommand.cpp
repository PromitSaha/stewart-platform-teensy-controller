#include "MoveCommand.h"

#include "../Config.h"
#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/ArgumentParser.h"
#include "../utils/PositionConverter.h"

MoveCommand::MoveCommand(MotionController& motionController)
    : motionController_(motionController)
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
    float positionMM;

    if (!parser.getInt(actuator))
    {
        Response::error("Missing actuator");
        return;
    }

    if (!parser.getFloat(positionMM))
    {
        Response::error("Missing position");
        return;
    }

    if (actuator < 1 || actuator > 6)
    {
        Response::error("Invalid actuator");
        return;
    }

    if (positionMM < ACTUATOR_MIN_MM ||
        positionMM > ACTUATOR_MAX_MM)
    {
        Response::error("Invalid position");
        return;
    }

    const int targetADC = PositionConverter::mmToADC(
        static_cast<size_t>(actuator), positionMM);

    if (motionController_.moveToPosition(
            static_cast<size_t>(actuator), targetADC))
    {
        Response::ok();
    }
    else
    {
        Response::error("Move failed");
    }
}
