#pragma once

#include <cstdint>

class Actuator
{
public:
    Actuator(uint8_t rpwmPin,
             uint8_t lpwmPin,
             uint8_t rightEnablePin,
             uint8_t leftEnablePin,
             uint8_t potentiometerPin);

    void initialize();

    void drive(int pwm);

    int readPositionADC();

    int currentPositionADC() const;

    void setTargetPositionADC(int target);

    bool hasTarget() const;

    int targetPositionADC() const;

    void clearTarget();

private:
    uint8_t rpwmPin_;
    uint8_t lpwmPin_;
    uint8_t rightEnablePin_;
    uint8_t leftEnablePin_;
    uint8_t potentiometerPin_;
    int currentPositionADC_;
    int targetPositionADC_;
    bool targetValid_;
};
