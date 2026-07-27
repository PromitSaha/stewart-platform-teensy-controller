#include "MotionController.h"

bool MotionController::move(int actuator, float position)
{
    (void)actuator;
    (void)position;

    // Hardware implementation will come later.

    return true;
}

void MotionController::stop()
{
    // TODO
}

bool MotionController::isBusy() const
{
    return false;
}