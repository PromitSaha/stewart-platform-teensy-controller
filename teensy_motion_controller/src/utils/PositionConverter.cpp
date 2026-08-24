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

using CalibrationTable = std::array<CalibrationPoint, 9>;

// Manually measured tables use one shared piecewise interpolation path.
constexpr CalibrationTable ACTUATOR_1_CALIBRATION = {{
    {0.0f, 55},
    {25.0f, 125},
    {50.0f, 232},
    {75.0f, 333},
    {100.0f, 438},
    {125.0f, 543},
    {150.0f, 648},
    {175.0f, 753},
    {202.0f, 866},
}};

constexpr CalibrationTable ACTUATOR_2_CALIBRATION = {{
    {0.0f, 87},
    {25.0f, 156},
    {50.0f, 263},
    {75.0f, 368},
    {100.0f, 473},
    {125.0f, 578},
    {150.0f, 685},
    {175.0f, 787},
    {202.0f, 900},
}};

constexpr CalibrationTable ACTUATOR_3_CALIBRATION = {{
    {0.0f, 2},
    {25.0f, 73},
    {50.0f, 179},
    {75.0f, 282},
    {100.0f, 390},
    {125.0f, 494},
    {150.0f, 600},
    {175.0f, 703},
    {202.0f, 818},
}};

constexpr CalibrationTable ACTUATOR_4_CALIBRATION = {{
    {0.0f, 86},
    {25.0f, 155},
    {50.0f, 260},
    {75.0f, 366},
    {100.0f, 472},
    {125.0f, 575},
    {150.0f, 683},
    {175.0f, 786},
    {202.0f, 900},
}};

constexpr CalibrationTable ACTUATOR_5_CALIBRATION = {{
    {0.0f, 88},
    {25.0f, 152},
    {50.0f, 257},
    {75.0f, 362},
    {100.0f, 468},
    {125.0f, 572},
    {150.0f, 679},
    {175.0f, 782},
    {202.0f, 896},
}};

// Manually measured actuator 6 calibration. Piecewise interpolation preserves
// local sensor behavior instead of assuming one linear slope over the stroke.
constexpr CalibrationTable ACTUATOR_6_CALIBRATION = {{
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

const CalibrationTable* calibrationFor(size_t actuatorId)
{
    if (actuatorId == 1)
    {
        return &ACTUATOR_1_CALIBRATION;
    }
    if (actuatorId == 2)
    {
        return &ACTUATOR_2_CALIBRATION;
    }
    if (actuatorId == 3)
    {
        return &ACTUATOR_3_CALIBRATION;
    }
    if (actuatorId == 4)
    {
        return &ACTUATOR_4_CALIBRATION;
    }
    if (actuatorId == 5)
    {
        return &ACTUATOR_5_CALIBRATION;
    }
    if (actuatorId == 6)
    {
        return &ACTUATOR_6_CALIBRATION;
    }
    return nullptr;
}

int calibratedMMToADC(const CalibrationTable& table, float mm)
{
    if (mm <= table.front().mm)
    {
        return table.front().adc;
    }

    if (mm >= table.back().mm)
    {
        return table.back().adc;
    }

    for (size_t i = 1; i < table.size(); ++i)
    {
        const CalibrationPoint& upper = table[i];
        if (mm <= upper.mm)
        {
            const CalibrationPoint& lower = table[i - 1];
            const float adc = interpolate(
                mm,
                lower.mm,
                upper.mm,
                static_cast<float>(lower.adc),
                static_cast<float>(upper.adc));
            return static_cast<int>(std::lround(adc));
        }
    }

    return table.back().adc;
}

float calibratedADCToMM(const CalibrationTable& table, int adc)
{
    if (adc <= table.front().adc)
    {
        return table.front().mm;
    }

    if (adc >= table.back().adc)
    {
        return table.back().mm;
    }

    for (size_t i = 1; i < table.size(); ++i)
    {
        const CalibrationPoint& upper = table[i];
        if (adc <= upper.adc)
        {
            const CalibrationPoint& lower = table[i - 1];
            return interpolate(
                static_cast<float>(adc),
                static_cast<float>(lower.adc),
                static_cast<float>(upper.adc),
                lower.mm,
                upper.mm);
        }
    }

    return table.back().mm;
}
}

int PositionConverter::mmToADC(size_t actuatorId, float mm)
{
    const CalibrationTable* calibration = calibrationFor(actuatorId);
    if (calibration != nullptr)
    {
        return calibratedMMToADC(*calibration, mm);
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
    const CalibrationTable* calibration = calibrationFor(actuatorId);
    if (calibration != nullptr)
    {
        return calibratedADCToMM(*calibration, adc);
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
