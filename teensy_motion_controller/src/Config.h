#pragma once

#include <cstddef>
#include <cstdint>
#include <Arduino.h>

struct ActuatorConfig
{
    uint8_t rpwmPin;
    uint8_t lpwmPin;
    uint8_t potPin;

    int minADC;
    int maxADC;
    bool configured;
};

constexpr ActuatorConfig ACTUATOR_CONFIGS[6] =
{
    {1, 2, A5, 85, 937, true}, // Actuator 1
    {3, 4, A4, 85, 937, true}, // Actuator 2
    {5, 6, A3, 85, 937, true}, // Actuator 3
    {7, 8, A2, 85, 937, true}, // Actuator 4
    {9, 10, A1, 85, 937, true}, // Actuator 5
    {11, 12, A0, 85, 937, true}   // Actuator 6
};

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr size_t NUM_ACTUATORS = 6;
constexpr size_t MAX_COMMAND_LENGTH = 128;
constexpr size_t MAX_RESPONSE_LENGTH = 128;
constexpr auto FIRMWARE_VERSION = "Stewart Motion Controller v1.0";

constexpr int DEFAULT_MOVE_PWM = 100;
constexpr float POSITION_KP = 1.0f;
constexpr int MIN_MOVE_PWM = 60;
constexpr int MAX_MOVE_PWM = 220;
constexpr int HOMING_PWM = 50;
constexpr float ACTUATOR_MIN_MM = 0.0f;
constexpr float ACTUATOR_MAX_MM = 202.0f;
constexpr int POSITION_TOLERANCE_ADC = 3;
