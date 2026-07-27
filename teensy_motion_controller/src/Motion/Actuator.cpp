#include "Actuator.h"

#include <Arduino.h>

Actuator::Actuator()
    : currentPosition_(0.0f),
      targetPosition_(0.0f),
      moving_(false)
{
}

void Actuator::initialize()
{
}

bool Actuator::moveTo(float position)
{
    targetPosition_ = position;
    moving_ = true;

    Serial.print("Target Position = ");
    Serial.println(position);

    return true;
}

void Actuator::stop()
{
    moving_ = false;
}

float Actuator::currentPosition() const
{
    return currentPosition_;
}

bool Actuator::isMoving() const
{
    return moving_;
}