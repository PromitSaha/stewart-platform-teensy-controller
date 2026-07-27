#include "StatusCommand.h"

#include "../Response.h"

const char* StatusCommand::name() const
{
    return "STATUS";
}

void StatusCommand::execute(const Packet&)
{
    Response::ready();
}
