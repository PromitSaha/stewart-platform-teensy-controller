#include "CommandProcessor.h"

#include <cstring>

#include "Motion/MotionController.h"
#include "Response.h"

CommandProcessor::CommandProcessor(
    MotionController& motionController)
    : stopCommand_(motionController),
      moveCommand_(motionController),
      pwmCommand_(motionController),
      topCommand_(motionController),
      bottomCommand_(motionController),
      homeCommand_(motionController),
      moveAllCommand_(motionController),
      pwmAllCommand_(motionController),
      commands_{
          &pingCommand_,
          &versionCommand_,
          &statusCommand_,
          &stopCommand_,
          &moveCommand_,
          &pwmCommand_,
          &topCommand_,
          &bottomCommand_,
          &homeCommand_,
          &moveAllCommand_,
          &pwmAllCommand_}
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
