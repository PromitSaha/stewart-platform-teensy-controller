#pragma once

#include "ICommand.h"

class MotionController;

class BottomCommand : public ICommand
{
public:
    explicit BottomCommand(MotionController& motionController);

    const char* name() const override;
    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};
