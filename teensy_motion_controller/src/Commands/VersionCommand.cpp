#include "VersionCommand.h"

#include "../Response.h"

const char* VersionCommand::name() const
{
    return "VERSION";
}

void VersionCommand::execute(const Packet&)
{
    Response::version();
}
