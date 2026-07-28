#include "MotionController.h"
#include "../Config.h"

MotionController::MotionController()
{
}

void MotionController::initialize()
{
    // for (int i = 0; i < NUM_ACTUATORS; ++i)
    // {
    //     actuators_[i].initialize();
    // }
    pinMode(MOTOR0_RPWM, OUTPUT);
    pinMode(MOTOR0_LPWM, OUTPUT);

    pinMode(MOTOR0_REN, OUTPUT);
    pinMode(MOTOR0_LEN, OUTPUT);

    digitalWrite(MOTOR0_REN, HIGH);
    digitalWrite(MOTOR0_LEN, HIGH);

    analogWrite(MOTOR0_RPWM, 0);
    analogWrite(MOTOR0_LPWM, 0);
}

bool MotionController::move(int actuator, float position)
{
    if (actuator != 0)
        return false;

    // Ignore the position for now.
    // Just move forward.
    Serial.println("MOVE COMMAND RECEIVED");
    analogWrite(MOTOR0_RPWM, 100);
    analogWrite(MOTOR0_LPWM, 0);

    return true;

    //return actuators_[actuator].moveTo(position);
}

void MotionController::stop()
{
    Serial.println("STOP COMMAND RECEIVED");

    analogWrite(MOTOR0_RPWM, 0);
    analogWrite(MOTOR0_LPWM, 0);

    // for (int i = 0; i < NUM_ACTUATORS; ++i)
    // {
    //     actuators_[i].stop();
    // }
}

bool MotionController::isBusy() const
{
    return false;
}