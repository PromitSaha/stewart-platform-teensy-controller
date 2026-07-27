#pragma once

class MotionController
{
public:
    bool move(int actuator, float position);

    void stop();

    bool isBusy() const;
};