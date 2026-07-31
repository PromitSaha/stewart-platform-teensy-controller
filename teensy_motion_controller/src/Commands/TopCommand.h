#pragma once

#include "ICommand.h"

class MotionController;

class TopCommand : public ICommand
{
public:
    explicit TopCommand(MotionController& motionController);

    const char* name() const override;
    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};
