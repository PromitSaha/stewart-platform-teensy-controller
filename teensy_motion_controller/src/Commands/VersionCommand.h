#pragma once

#include "ICommand.h"

class VersionCommand : public ICommand
{
public:
    const char* name() const override;

    void execute(const Packet& packet) override;
};
