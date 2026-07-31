#pragma once

#include <cstddef>
#include <cstdint>
#include <Arduino.h>

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr size_t NUM_ACTUATORS = 1;
constexpr size_t MAX_COMMAND_LENGTH = 128;
constexpr size_t MAX_RESPONSE_LENGTH = 128;
constexpr auto FIRMWARE_VERSION = "Stewart Motion Controller v1.0";

constexpr int DEFAULT_MOVE_PWM = 100;
constexpr float POSITION_KP = 0.25f;
constexpr int MIN_MOVE_PWM = 35;
constexpr int MAX_MOVE_PWM = 150;
constexpr int HOMING_PWM = 50;
constexpr int ACTUATOR_MIN_ADC = 85;
constexpr int ACTUATOR_MAX_ADC = 937;
constexpr float ACTUATOR_MIN_MM = 0.0f;
constexpr float ACTUATOR_MAX_MM = 202.0f;
constexpr int POSITION_TOLERANCE_ADC = 3;

// ===========================
// Motor 0 Pins
// ===========================

constexpr uint8_t MOTOR0_RPWM = 2;
constexpr uint8_t MOTOR0_LPWM = 3;

constexpr uint8_t MOTOR0_REN = 4;
constexpr uint8_t MOTOR0_LEN = 5;

constexpr uint8_t MOTOR0_POT = A0;
