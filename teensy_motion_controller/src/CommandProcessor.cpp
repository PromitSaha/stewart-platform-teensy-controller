#include "CommandProcessor.h"

#include <cstring>

#include "Motion/MotionController.h"
#include "Response.h"

CommandProcessor::CommandProcessor(
    MotionController& motionController)
    : stopCommand_(motionController),
      moveCommand_(motionController),
      commands_{
          &pingCommand_,
          &versionCommand_,
          &statusCommand_,
          &stopCommand_,
          &moveCommand_}
{
}

void CommandProcessor::process(const Packet& packet)
{
    if (!packet.valid)
    {
        return;
    }

    for (ICommand* command : commands_)
    {
        if (std::strcmp(packet.command, command->name()) == 0)
        {
            command->execute(packet);
            return;
        }
    }

    Response::error("Unknown command");
}
