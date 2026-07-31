#include "HomeCommand.h"

#include "../Config.h"
#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/PositionConverter.h"

HomeCommand::HomeCommand(MotionController& motionController)
    : motionController_(motionController)
{
}

const char* HomeCommand::name() const
{
    return "HOME";
}

void HomeCommand::execute(const Packet&)
{
    for (size_t actuatorId = 1;
         actuatorId <= NUM_ACTUATORS;
         ++actuatorId)
    {
        const int targetADC =
            PositionConverter::mmToADC(actuatorId, 100.0f);

        if (!motionController_.moveToPosition(actuatorId, targetADC))
        {
            Response::error("Move failed");
            return;
        }
    }

    Response::ok();
}
