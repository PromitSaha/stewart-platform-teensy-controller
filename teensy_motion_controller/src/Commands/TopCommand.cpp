#include "TopCommand.h"

#include "../Config.h"
#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/PositionConverter.h"

TopCommand::TopCommand(MotionController& motionController)
    : motionController_(motionController)
{
}

const char* TopCommand::name() const
{
    return "TOP";
}

void TopCommand::execute(const Packet&)
{
    for (size_t actuatorId = 1;
         actuatorId <= NUM_ACTUATORS;
         ++actuatorId)
    {
        const int targetADC =
            PositionConverter::mmToADC(actuatorId, 200.0f);

        if (!motionController_.moveToPosition(actuatorId, targetADC))
        {
            Response::error("Move failed");
            return;
        }
    }

    Response::ok();
}
