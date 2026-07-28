#include "CommandProcessor.h"

#include <cstring>

#include "Commands/ICommand.h"
#include "Commands/PingCommand.h"
#include "Commands/StatusCommand.h"
#include "Commands/StopCommand.h"
#include "Commands/VersionCommand.h"
#include "Commands/MoveCommand.h"
#include "Motion/MotionController.h"
#include "Response.h"

namespace
{
    MotionController motionController;

    PingCommand pingCommand;
    VersionCommand versionCommand;
    StatusCommand statusCommand;
    StopCommand stopCommand(motionController);
    MoveCommand moveCommand(motionController);

    ICommand* commands[] =
    {
        &pingCommand,
        &versionCommand,
        &statusCommand,
        &stopCommand,
        &moveCommand
    };

    constexpr size_t NUM_COMMANDS =
        sizeof(commands) / sizeof(commands[0]);
}

CommandProcessor::CommandProcessor()
{
    motionController.initialize();
}

void CommandProcessor::process(const Packet& packet)
{
    if (!packet.valid)
    {
        return;
    }

    for (size_t i = 0; i < NUM_COMMANDS; ++i)
    {
        if (std::strcmp(packet.command, commands[i]->name()) == 0)
        {
            commands[i]->execute(packet);
            return;
        }
    }

    Response::error("Unknown command");
}
