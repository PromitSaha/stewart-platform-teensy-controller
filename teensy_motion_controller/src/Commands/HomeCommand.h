#pragma once

#include "ICommand.h"

class MotionController;

class HomeCommand : public ICommand
{
public:
    explicit HomeCommand(MotionController& motionController);

    const char* name() const override;
    void execute(const Packet& packet) override;

private:
    MotionController& motionController_;
};
