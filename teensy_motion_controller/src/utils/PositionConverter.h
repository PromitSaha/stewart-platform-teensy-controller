#pragma once

#include <cstddef>

class PositionConverter
{
public:
    static int mmToADC(size_t actuatorId, float mm);

    static float adcToMM(size_t actuatorId, int adc);
};
