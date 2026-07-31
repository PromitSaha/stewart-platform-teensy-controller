#include "PositionConverter.h"

#include <algorithm>
#include <cmath>

#include "../Config.h"

int PositionConverter::mmToADC(size_t actuatorId, float mm)
{
    const ActuatorConfig& config = ACTUATOR_CONFIGS[actuatorId - 1];

    // Linear calibration: retracted is 0 mm; extended is 202 mm.
    const float clampedMM =
        std::clamp(mm, ACTUATOR_MIN_MM, ACTUATOR_MAX_MM);
    const float normalized =
        (clampedMM - ACTUATOR_MIN_MM) /
        (ACTUATOR_MAX_MM - ACTUATOR_MIN_MM);
    const float adc =
        static_cast<float>(config.minADC) +
        normalized *
            static_cast<float>(config.maxADC - config.minADC);

    return static_cast<int>(std::lround(adc));
}

float PositionConverter::adcToMM(size_t actuatorId, int adc)
{
    const ActuatorConfig& config = ACTUATOR_CONFIGS[actuatorId - 1];

    // Use the same linear calibration in the reverse direction.
    const int clampedADC =
        std::clamp(adc, config.minADC, config.maxADC);
    const float normalized =
        static_cast<float>(clampedADC - config.minADC) /
        static_cast<float>(config.maxADC - config.minADC);

    return ACTUATOR_MIN_MM +
           normalized * (ACTUATOR_MAX_MM - ACTUATOR_MIN_MM);
}
