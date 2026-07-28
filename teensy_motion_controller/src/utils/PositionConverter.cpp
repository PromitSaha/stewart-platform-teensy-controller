#include "PositionConverter.h"

#include <algorithm>
#include <cmath>

#include "../Config.h"

int PositionConverter::mmToADC(float mm)
{
    // Linear calibration: retracted is 0 mm; extended is 202 mm.
    const float clampedMM =
        std::clamp(mm, ACTUATOR_MIN_MM, ACTUATOR_MAX_MM);
    const float normalized =
        (clampedMM - ACTUATOR_MIN_MM) /
        (ACTUATOR_MAX_MM - ACTUATOR_MIN_MM);
    const float adc =
        static_cast<float>(ACTUATOR_MIN_ADC) +
        normalized *
            static_cast<float>(ACTUATOR_MAX_ADC -
                               ACTUATOR_MIN_ADC);

    return static_cast<int>(std::lround(adc));
}

float PositionConverter::adcToMM(int adc)
{
    // Use the same linear calibration in the reverse direction.
    const int clampedADC =
        std::clamp(adc, ACTUATOR_MIN_ADC, ACTUATOR_MAX_ADC);
    const float normalized =
        static_cast<float>(clampedADC - ACTUATOR_MIN_ADC) /
        static_cast<float>(ACTUATOR_MAX_ADC -
                           ACTUATOR_MIN_ADC);

    return ACTUATOR_MIN_MM +
           normalized * (ACTUATOR_MAX_MM - ACTUATOR_MIN_MM);
}
