#pragma once

class Actuator
{
public:
    Actuator();

    void initialize();

    bool moveTo(float position);

    void stop();

    float currentPosition() const;

    bool isMoving() const;

private:
    float currentPosition_;
    float targetPosition_;
    bool moving_;
};