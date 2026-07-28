#pragma once

#include <cstddef>
#include <cstdint>
#include <Arduino.h>

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint8_t NUM_ACTUATORS = 6;
constexpr size_t MAX_COMMAND_LENGTH = 128;
constexpr size_t MAX_RESPONSE_LENGTH = 128;
constexpr auto FIRMWARE_VERSION = "Stewart Motion Controller v1.0";


// ===========================
// Motor 0 Pins
// ===========================

constexpr uint8_t MOTOR0_RPWM = 2;
constexpr uint8_t MOTOR0_LPWM = 3;

constexpr uint8_t MOTOR0_REN = 4;
constexpr uint8_t MOTOR0_LEN = 5;

constexpr uint8_t MOTOR0_POT = A0;