#pragma once

#include <Arduino.h>

// Non-blocking reader for WIT 0x55/0x53 orientation packets. The IMU uses a
// hardware UART; validated telemetry is emitted on USB Serial for the PC GUI.
class Wt901Imu
{
public:
    explicit Wt901Imu(HardwareSerial& sensorSerial);

    void initialize();
    void update();

private:
    struct Orientation
    {
        float rollDegrees;
        float pitchDegrees;
        float yawDegrees;
        uint32_t timestampMs;
        bool valid;
    };

    static constexpr uint8_t FRAME_HEADER = 0x55;
    static constexpr uint8_t ANGLE_FRAME_TYPE = 0x53;
    static constexpr size_t FRAME_SIZE = 11;

    bool feed(uint8_t byte);
    bool decodeAngleFrame();
    void resynchronize();
    void resetParser();
    void startCurrentBaud();
    void selectNextBaud();
    uint32_t currentSensorBaud() const;
    void printOrientation() const;
    void printStatus() const;

    HardwareSerial& sensorSerial_;
    uint8_t frame_[FRAME_SIZE];
    size_t frameLength_;
    uint32_t validFrames_;
    uint32_t checksumErrors_;
    Orientation orientation_;
    size_t baudIndex_;
    uint32_t baudStartedAtMs_;
    uint32_t lastValidAngleMs_;
    uint32_t lastOutputUs_;
    uint32_t lastStatusMs_;
    bool baudLocked_;
};
