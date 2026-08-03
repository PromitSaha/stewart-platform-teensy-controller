#include "ControlAlgorithm.h"

#include <Arduino.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "../Config.h"

namespace
{
constexpr uint32_t DEBUG_PRINT_INTERVAL_MS = 100;

void logControlUpdate(int currentADC,
                      int targetADC,
                      int errorADC,
                      float pwmBeforeClamping,
                      int finalPWM)
{
    static uint32_t lastDebugPrint = 0;
    const uint32_t now = millis();

    if (now - lastDebugPrint < DEBUG_PRINT_INTERVAL_MS)
    {
        return;
    }

    lastDebugPrint = now;

    Serial.print("Current: ");
    Serial.println(currentADC);
    Serial.print("Target : ");
    Serial.println(targetADC);
    Serial.print("Error  : ");
    Serial.println(errorADC);
    Serial.println("");
    Serial.print("Raw PWM: ");
    Serial.println(static_cast<int>(pwmBeforeClamping));
    Serial.print("PWM    : ");
    Serial.println(finalPWM);
    Serial.println("");
    Serial.println("---------------");
    Serial.println("");
}
}

int ControlAlgorithm::computeOutput(int currentPositionADC,
                                    int targetPositionADC,
                                    bool targetValid,
                                    float desiredVelocityADCPerSecond,
                                    float maximumVelocityADCPerSecond)
{
    if (!targetValid)
    {
        return 0;
    }

    const int error = targetPositionADC - currentPositionADC;
    const bool trajectoryMoving =
        std::fabs(desiredVelocityADCPerSecond) > 0.01f &&
        maximumVelocityADCPerSecond > 0.0f;

    if (!trajectoryMoving &&
        std::abs(error) <= POSITION_TOLERANCE_ADC)
    {
        logControlUpdate(currentPositionADC,
                         targetPositionADC,
                         error,
                         0.0f,
                         0);
        return 0;
    }

    float velocityFeedforward = 0.0f;
    if (trajectoryMoving)
    {
        const float normalizedVelocity = std::clamp(
            std::fabs(desiredVelocityADCPerSecond) /
                maximumVelocityADCPerSecond,
            0.0f,
            1.0f);
        const float feedforwardMagnitude =
            static_cast<float>(MIN_MOVE_PWM) +
            normalizedVelocity *
                static_cast<float>(MAX_MOVE_PWM - MIN_MOVE_PWM);
        velocityFeedforward = std::copysign(
            feedforwardMagnitude, desiredVelocityADCPerSecond);
    }

    const float positionCorrection =
        POSITION_KP * static_cast<float>(error);
    const float rawPWM = velocityFeedforward + positionCorrection;
    float clampedPWM = std::clamp(
        rawPWM,
        -static_cast<float>(MAX_MOVE_PWM),
        static_cast<float>(MAX_MOVE_PWM));

    // Any nonzero correction must overcome actuator static friction.
    if (clampedPWM != 0.0f &&
        std::fabs(clampedPWM) < static_cast<float>(MIN_MOVE_PWM))
    {
        clampedPWM = std::copysign(
            static_cast<float>(MIN_MOVE_PWM), clampedPWM);
    }

    const int output = static_cast<int>(std::lround(clampedPWM));

    logControlUpdate(currentPositionADC,
                     targetPositionADC,
                     error,
                     rawPWM,
                     output);

    return output;
}
