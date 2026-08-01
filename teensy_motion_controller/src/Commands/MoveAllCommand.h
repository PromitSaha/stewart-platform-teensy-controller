#pragma once

#include "ICommand.h"

class MotionController;

class MoveAllCommand : public ICommand
{
public:
    explicit MoveAllCommand(MotionController& motionController);

    const char* name() const override;
    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};
