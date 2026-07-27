#pragma once

#include <cstddef>
#include <cstdint>

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint8_t NUM_ACTUATORS = 6;
constexpr size_t MAX_COMMAND_LENGTH = 128;
constexpr size_t MAX_RESPONSE_LENGTH = 128;
constexpr auto FIRMWARE_VERSION = "Stewart Motion Controller v1.0";
