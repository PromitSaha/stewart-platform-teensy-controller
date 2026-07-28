#pragma once

class PositionConverter
{
public:
    static int mmToADC(float mm);

    static float adcToMM(int adc);
};
