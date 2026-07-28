#include "src/Config.h"
#include "src/Packet.h"
#include "src/SerialParser.h"
#include "src/CommandProcessor.h"

SerialParser parser;
CommandProcessor commandProcessor;

void setup()
{
    Serial.begin(SERIAL_BAUD);

    while (!Serial && millis() < 5000)
    {
    }

    Serial.println(FIRMWARE_VERSION);
    Serial.println("READY");
}

void loop()
{
    Packet packet;

    if (parser.read(packet))
    {
        commandProcessor.process(packet);
    }

    static uint32_t lastPrint = 0;

    if (millis() - lastPrint >= 100)
    {
        lastPrint = millis();

        Serial.print("ADC: ");
        Serial.println(analogRead(MOTOR0_POT));
    }
}