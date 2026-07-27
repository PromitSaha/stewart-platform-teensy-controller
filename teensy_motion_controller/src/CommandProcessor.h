#pragma once

#include "Packet.h"

class CommandProcessor
{
public:
    CommandProcessor();

    void process(const Packet& packet);
};