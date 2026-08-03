#include "PositionConverter.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "../Config.h"

namespace
{
struct CalibrationPoint
{
    float mm;
    int adc;
};

constexpr size_t ACTUATOR_6_ID = 6;

// Manually measured actuator 6 calibration. Piecewise interpolation preserves
// local sensor behavior instead of assuming one linear slope over the stroke.
constexpr std::array<CalibrationPoint, 9> ACTUATOR_6_CALIBRATION = {{
    {0.0f, 88},
    {25.0f, 157},
    {50.0f, 263},
    {75.0f, 366},
    {100.0f, 473},
    {125.0f, 578},
    {150.0f, 683},
    {175.0f, 786},
    {202.0f, 899},
}};

float interpolate(float input,
                  float input0,
                  float input1,
                  float output0,
                  float output1)
{
    const float ratio = (input - input0) / (input1 - input0);
    return output0 + ratio * (output1 - output0);
}

int actuator6MMToADC(float mm)
{
    if (mm <= ACTUATOR_6_CALIBRATION.front().mm)
    {
        return ACTUATOR_6_CALIBRATION.front().adc;
    }

    if (mm >= ACTUATOR_6_CALIBRATION.back().mm)
    {
        return ACTUATOR_6_CALIBRATION.back().adc;
    }

    for (size_t i = 1; i < ACTUATOR_6_CALIBRATION.size(); ++i)
    {
        const CalibrationPoint& upper = ACTUATOR_6_CALIBRATION[i];
        if (mm <= upper.mm)
        {
            const CalibrationPoint& lower =
                ACTUATOR_6_CALIBRATION[i - 1];
            const float adc = interpolate(
                mm,
                lower.mm,
                upper.mm,
                static_cast<float>(lower.adc),
                static_cast<float>(upper.adc));
            return static_cast<int>(std::lround(adc));
        }
    }

    return ACTUATOR_6_CALIBRATION.back().adc;
}

float actuator6ADCToMM(int adc)
{
    if (adc <= ACTUATOR_6_CALIBRATION.front().adc)
    {
        return ACTUATOR_6_CALIBRATION.front().mm;
    }

    if (adc >= ACTUATOR_6_CALIBRATION.back().adc)
    {
        return ACTUATOR_6_CALIBRATION.back().mm;
    }

    for (size_t i = 1; i < ACTUATOR_6_CALIBRATION.size(); ++i)
    {
        const CalibrationPoint& upper = ACTUATOR_6_CALIBRATION[i];
        if (adc <= upper.adc)
        {
            const CalibrationPoint& lower =
                ACTUATOR_6_CALIBRATION[i - 1];
            return interpolate(
                static_cast<float>(adc),
                static_cast<float>(lower.adc),
                static_cast<float>(upper.adc),
                lower.mm,
                upper.mm);
        }
    }

    return ACTUATOR_6_CALIBRATION.back().mm;
}
}

int PositionConverter::mmToADC(size_t actuatorId, float mm)
{
    if (actuatorId == ACTUATOR_6_ID)
    {
        return actuator6MMToADC(mm);
    }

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
    if (actuatorId == ACTUATOR_6_ID)
    {
        return actuator6ADCToMM(adc);
    }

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
