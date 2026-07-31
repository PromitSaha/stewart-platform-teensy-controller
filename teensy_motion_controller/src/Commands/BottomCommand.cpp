#include "BottomCommand.h"

#include "../Config.h"
#include "../Motion/MotionController.h"
#include "../Response.h"
#include "../utils/PositionConverter.h"

BottomCommand::BottomCommand(MotionController& motionController)
    : motionController_(motionController)
{
}

const char* BottomCommand::name() const
{
    return "BOTTOM";
}

void BottomCommand::execute(const Packet&)
{
    for (size_t actuatorId = 1;
         actuatorId <= NUM_ACTUATORS;
         ++actuatorId)
    {
        const int targetADC =
            PositionConverter::mmToADC(actuatorId, 0.0f);

        if (!motionController_.moveToPosition(actuatorId, targetADC))
        {
            Response::error("Move failed");
            return;
        }
    }

    Response::ok();
}
