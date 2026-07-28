#include "ControlAlgorithm.h"

#include "../Config.h"

int ControlAlgorithm::computeOutput(int currentPositionADC,
                                    int targetPositionADC,
                                    bool targetValid)
{
    if (!targetValid)
    {
        return 0;
    }

    const int error = targetPositionADC - currentPositionADC;

    if (error > 0)
    {
        return DEFAULT_MOVE_PWM;
    }

    if (error < 0)
    {
        return -DEFAULT_MOVE_PWM;
    }

    return 0;
}
