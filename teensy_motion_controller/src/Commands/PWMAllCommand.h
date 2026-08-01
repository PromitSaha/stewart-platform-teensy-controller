#pragma once

#include "ICommand.h"

class MotionController;

class PWMAllCommand : public ICommand
{
public:
    explicit PWMAllCommand(MotionController& motionController);

    const char* name() const override;
    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};
