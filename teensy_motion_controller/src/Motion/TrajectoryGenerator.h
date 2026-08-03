#pragma once

class TrajectoryGenerator
{
public:
    TrajectoryGenerator();

    void start(float currentPosition,
               float targetPosition,
               float maximumVelocity,
               float acceleration);

    void stop();

    float update(float deltaSeconds);

    bool active() const;

    float velocity() const;

private:
    float position_;
    float target_;
    float speed_;
    float maximumVelocity_;
    float acceleration_;
    float direction_;
    bool active_;
};
