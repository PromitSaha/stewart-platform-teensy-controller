#include "SerialParser.h"

#include <Arduino.h>
#include <cstring>

bool SerialParser::read(Packet& packet)
{
    while (Serial.available())
    {
        char c = Serial.read();

        // Ignore carriage return
        if (c == '\r')
        {
            continue;
        }

        // End of packet
        if (c == '\n')
        {
            buffer[index] = '\0';

            packet.clear();

            char* space = std::strchr(buffer, ' ');

            if (space == nullptr)
            {
                std::strncpy(packet.command,
                             buffer,
                             sizeof(packet.command) - 1);

                packet.command[sizeof(packet.command) - 1] = '\0';
            }
            else
            {
                *space = '\0';

                std::strncpy(packet.command,
                             buffer,
                             sizeof(packet.command) - 1);

                packet.command[sizeof(packet.command) - 1] = '\0';

                std::strncpy(packet.arguments,
                             space + 1,
                             sizeof(packet.arguments) - 1);

                packet.arguments[sizeof(packet.arguments) - 1] = '\0';
            }

            packet.valid = true;

            index = 0;

            return true;
        }

        // Prevent buffer overflow
        if (index < MAX_COMMAND_LENGTH - 1)
        {
            buffer[index++] = c;
        }
    }

    return false;
}