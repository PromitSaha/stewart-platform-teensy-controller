#include "Response.h"

#include <Arduino.h>

#include "Config.h"

void Response::ok()
{
    Serial.println("OK");
}

void Response::ready()
{
    Serial.println("READY");
}

void Response::version()
{
    Serial.println(FIRMWARE_VERSION);
}

void Response::text(const char* message)
{
    Serial.println(message);
}

void Response::error(const char* message)
{
    Serial.print("ERROR: ");
    Serial.println(message);
}