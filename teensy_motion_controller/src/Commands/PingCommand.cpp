#include "PingCommand.h"

#include "../Response.h"

const char* PingCommand::name() const
{
    return "PING";
}

void PingCommand::execute(const Packet&)
{
    Response::text("PONG");
}
