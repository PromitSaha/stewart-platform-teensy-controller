#pragma once

#include "Commands/BottomCommand.h"
#include "Commands/HomeCommand.h"
#include "Commands/ICommand.h"
#include "Commands/MoveCommand.h"
#include "Commands/MoveAllCommand.h"
#include "Commands/PingCommand.h"
#include "Commands/PWMCommand.h"
#include "Commands/PWMAllCommand.h"
#include "Commands/StatusCommand.h"
#include "Commands/StopCommand.h"
#include "Commands/TopCommand.h"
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
    PWMCommand pwmCommand_;
    TopCommand topCommand_;
    BottomCommand bottomCommand_;
    HomeCommand homeCommand_;
    MoveAllCommand moveAllCommand_;
    PWMAllCommand pwmAllCommand_;
    ICommand* commands_[11];
};
