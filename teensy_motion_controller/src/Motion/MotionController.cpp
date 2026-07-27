#include "MotionController.h"

MotionController::MotionController()
{
}

void MotionController::initialize()
{
    for (int i = 0; i < NUM_ACTUATORS; ++i)
    {
        actuators_[i].initialize();
    }
}

bool MotionController::move(int actuator, float position)
{
    return actuators_[actuator].moveTo(position);
}

void MotionController::stop()
{
    for (int i = 0; i < NUM_ACTUATORS; ++i)
    {
        actuators_[i].stop();
    }
}

bool MotionController::isBusy() const
{
    return false;
}