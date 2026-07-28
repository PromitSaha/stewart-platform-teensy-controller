#pragma once

#include "ICommand.h"

class MotionController;

class MoveCommand : public ICommand
{
public:
    explicit MoveCommand(MotionController& motionController);

    const char* name() const override;

    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};
