#include "Actuator.h"

#include <Arduino.h>

Actuator::Actuator(uint8_t rpwmPin,
                   uint8_t lpwmPin,
                   uint8_t rightEnablePin,
                   uint8_t leftEnablePin,
                   uint8_t potentiometerPin)
    : rpwmPin_(rpwmPin),
      lpwmPin_(lpwmPin),
      rightEnablePin_(rightEnablePin),
      leftEnablePin_(leftEnablePin),
      potentiometerPin_(potentiometerPin),
      currentPositionADC_(0),
      targetPositionADC_(0),
      targetValid_(false)
{
}

void Actuator::initialize()
{
    pinMode(rpwmPin_, OUTPUT);
    pinMode(lpwmPin_, OUTPUT);
    pinMode(rightEnablePin_, OUTPUT);
    pinMode(leftEnablePin_, OUTPUT);
    pinMode(potentiometerPin_, INPUT);

    digitalWrite(rightEnablePin_, HIGH);
    digitalWrite(leftEnablePin_, HIGH);

    drive(0);
}

void Actuator::drive(int pwm)
{
    // analogWrite(rpwmPin_, 0);
    // analogWrite(lpwmPin_, 100);
    
    if (pwm > 255)
    {
        pwm = 255;
    }
    else if (pwm < -255)
    {
        pwm = -255;
    }

    if (pwm > 0)
    {
        analogWrite(rpwmPin_, 0);
        analogWrite(lpwmPin_, -pwm);
    }
    else if (pwm < 0)
    {
        analogWrite(rpwmPin_, pwm);
        analogWrite(lpwmPin_, 0);
    }
    else
    {
        analogWrite(rpwmPin_, 0);
        analogWrite(lpwmPin_, 0);
    }
}

int Actuator::readPositionADC()
{
    currentPositionADC_ = analogRead(potentiometerPin_);
    return currentPositionADC_;
}

int Actuator::currentPositionADC() const
{
    return currentPositionADC_;
}

void Actuator::setTargetPositionADC(int target)
{
    targetPositionADC_ = target;
    targetValid_ = true;
}

bool Actuator::hasTarget() const
{
    return targetValid_;
}

int Actuator::targetPositionADC() const
{
    return targetPositionADC_;
}

void Actuator::clearTarget()
{
    targetValid_ = false;
}
