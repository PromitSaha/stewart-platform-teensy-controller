#pragma once

#include "ICommand.h"
#include "../Motion/MotionController.h"

class StopCommand : public ICommand
{
public:
    explicit StopCommand(MotionController& motionController);

    const char* name() const override;
    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};