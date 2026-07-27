#pragma once

#include "Actuator.h"

class MotionController
{
public:
    MotionController();

    void initialize();

    bool move(int actuator, float position);

    void stop();

    bool isBusy() const;

private:
    static constexpr int NUM_ACTUATORS = 6;

    Actuator actuators_[NUM_ACTUATORS];
};