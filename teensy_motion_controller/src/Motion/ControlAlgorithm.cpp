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
                                    bool targetValid)
{
    if (!targetValid)
    {
        return 0;
    }

    const int error = targetPositionADC - currentPositionADC;

    // Scale PWM with position error, while preserving enough output
    // to move the actuator and limiting the maximum drive.
    const float proportionalPWM =
        POSITION_KP * static_cast<float>(std::abs(error));
    const float clampedPWM = std::clamp(
        proportionalPWM,
        static_cast<float>(MIN_MOVE_PWM),
        static_cast<float>(MAX_MOVE_PWM));
    const int pwm = static_cast<int>(std::lround(clampedPWM));

    const int output =
        std::abs(error) <= POSITION_TOLERANCE_ADC
            ? 0
            : (error > 0 ? pwm : -pwm);

    logControlUpdate(currentPositionADC,
                     targetPositionADC,
                     error,
                     proportionalPWM,
                     output);

    return output;
}
