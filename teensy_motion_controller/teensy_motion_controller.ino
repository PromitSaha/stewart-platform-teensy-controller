#include "src/Config.h"
#include "src/Packet.h"
#include "src/SerialParser.h"
#include "src/CommandProcessor.h"
#include "src/IMU/Wt901Imu.h"
#include "src/Motion/MotionController.h"

SerialParser parser;
MotionController motionController;
CommandProcessor commandProcessor(motionController);
Wt901Imu imu(Serial5);

void setup()
{
    Serial.begin(SERIAL_BAUD);
    motionController.initialize();
    imu.initialize();

    while (!Serial && millis() < 5000)
    {
    }

    Serial.println(FIRMWARE_VERSION);
    Serial.println("# WT901 UART: Serial5 RX=21 TX=20");
    Serial.println("READY");
}

void loop()
{
    // Service the sensor on every iteration; parsing never waits for bytes.
    imu.update();

    Packet packet;

    if (parser.read(packet))
    {
        commandProcessor.process(packet);
    }

    motionController.update();

    static uint32_t lastPrint = 0;

    if (millis() - lastPrint >= 100)
    {
        lastPrint = millis();

        for (size_t actuatorId = 1;
             actuatorId <= NUM_ACTUATORS;
             ++actuatorId)
        {
            Serial.print("A");
            Serial.print(actuatorId);
            Serial.print(": ");
            Serial.print(
                motionController.status(actuatorId).currentPositionADC);

            if (actuatorId < NUM_ACTUATORS)
            {
                Serial.print("  ");
            }
        }

        Serial.println("");
    }
}
