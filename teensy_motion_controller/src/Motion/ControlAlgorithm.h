#pragma once

class ControlAlgorithm
{
public:
    int computeOutput(int currentPositionADC,
                      int targetPositionADC,
                      bool targetValid,
                      float desiredVelocityADCPerSecond,
                      float maximumVelocityADCPerSecond);
};
