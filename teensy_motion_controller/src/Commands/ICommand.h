#pragma once

#include "../Packet.h"

class ICommand
{
public:
    virtual ~ICommand() = default;

    virtual const char* name() const = 0;

    virtual void execute(const Packet& packet) = 0;
};