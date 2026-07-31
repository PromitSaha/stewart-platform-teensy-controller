#pragma once

#include "ICommand.h"

class MotionController;

class PWMCommand : public ICommand
{
public:
    explicit PWMCommand(MotionController& motionController);

    const char* name() const override;
    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};
