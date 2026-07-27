#include "StopCommand.h"

#include "../Response.h"

const char* StopCommand::name() const
{
    return "STOP";
}

void StopCommand::execute(const Packet&)
{
    Response::ok();
}
