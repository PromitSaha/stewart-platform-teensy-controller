#pragma once

#include "Commands/ICommand.h"
#include "Commands/MoveCommand.h"
#include "Commands/PingCommand.h"
#include "Commands/StatusCommand.h"
#include "Commands/StopCommand.h"
#include "Commands/VersionCommand.h"
#include "Packet.h"

class MotionController;

class CommandProcessor
{
public:
    explicit CommandProcessor(MotionController& motionController);

    void process(const Packet& packet);

private:
    PingCommand pingCommand_;
    VersionCommand versionCommand_;
    StatusCommand statusCommand_;
    StopCommand stopCommand_;
    MoveCommand moveCommand_;
    ICommand* commands_[5];
};
