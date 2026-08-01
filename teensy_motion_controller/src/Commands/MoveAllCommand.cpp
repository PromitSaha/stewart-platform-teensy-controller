#include "MoveAllCommand.h"

#include <array>

#include "../Config.h"
#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/ArgumentParser.h"
#include "../utils/PositionConverter.h"

MoveAllCommand::MoveAllCommand(MotionController& motionController)
    : motionController_(motionController)
{
}

const char* MoveAllCommand::name() const
{
    return "MOVEALL";
}

void MoveAllCommand::execute(const Packet& packet)
{
    ArgumentParser parser(packet.arguments);
    std::array<float, NUM_ACTUATORS> positionsMM{};
    std::array<int, NUM_ACTUATORS> targetsADC{};

    // Validate every target before changing any actuator state.
    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        if (!parser.getFloat(positionsMM[i]) ||
            positionsMM[i] < ACTUATOR_MIN_MM ||
            positionsMM[i] > ACTUATOR_MAX_MM)
        {
            Response::error("Invalid position");
            return;
        }

        if (!ACTUATOR_CONFIGS[i].configured)
        {
            Response::error("Actuator not configured");
            return;
        }

        targetsADC[i] =
            PositionConverter::mmToADC(i + 1, positionsMM[i]);
    }

    char extraArgument[2];
    if (parser.getString(extraArgument, sizeof(extraArgument)))
    {
        Response::error("Invalid position");
        return;
    }

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        if (!motionController_.moveToPosition(i + 1, targetsADC[i]))
        {
            motionController_.stopAll();
            Response::error("Move failed");
            return;
        }
    }

    Response::ok();
}
