#include "Wt901Imu.h"

#include <cstring>

namespace
{
constexpr uint32_t OUTPUT_PERIOD_US = 20000; // Cap USB telemetry at 50 Hz.
constexpr uint32_t STATUS_PERIOD_MS = 250;
constexpr uint32_t LIVE_TIMEOUT_MS = 250;
constexpr uint32_t REDETECT_TIMEOUT_MS = 2000;
constexpr uint32_t BAUD_PROBE_TIME_MS = 1500;

// The WT901 commonly defaults to 9600 baud. These additional rates cover the
// usual configurations used for higher update frequencies.
constexpr uint32_t SENSOR_BAUDS[] = {
    115200, 9600, 57600, 38400, 19200, 4800, 230400
};
constexpr size_t SENSOR_BAUD_COUNT =
    sizeof(SENSOR_BAUDS) / sizeof(SENSOR_BAUDS[0]);

int16_t readInt16(const uint8_t* bytes)
{
    return static_cast<int16_t>(
        static_cast<uint16_t>(bytes[0]) |
        (static_cast<uint16_t>(bytes[1]) << 8));
}
}

Wt901Imu::Wt901Imu(HardwareSerial& sensorSerial)
    : sensorSerial_(sensorSerial),
      frame_{},
      frameLength_(0),
      validFrames_(0),
      checksumErrors_(0),
      orientation_{0.0f, 0.0f, 0.0f, 0, false},
      baudIndex_(0),
      baudStartedAtMs_(0),
      lastValidAngleMs_(0),
      lastOutputUs_(0),
      lastStatusMs_(0),
      baudLocked_(false)
{
}

void Wt901Imu::initialize()
{
    // Teensy 4.1 Serial5 uses RX5 pin 21 and TX5 pin 20.
    startCurrentBaud();
}

void Wt901Imu::update()
{
    while (sensorSerial_.available() > 0)
    {
        const uint8_t byte = static_cast<uint8_t>(sensorSerial_.read());
        if (!feed(byte))
        {
            continue;
        }

        baudLocked_ = true;
        lastValidAngleMs_ = orientation_.timestampMs;

        const uint32_t nowUs = micros();
        if (nowUs - lastOutputUs_ >= OUTPUT_PERIOD_US)
        {
            lastOutputUs_ = nowUs;
            printOrientation();
        }
    }

    const uint32_t nowMs = millis();
    if (!baudLocked_ && nowMs - baudStartedAtMs_ >= BAUD_PROBE_TIME_MS)
    {
        selectNextBaud();
    }
    else if (baudLocked_ &&
             nowMs - lastValidAngleMs_ >= REDETECT_TIMEOUT_MS)
    {
        baudLocked_ = false;
        selectNextBaud();
    }

    if (nowMs - lastStatusMs_ >= STATUS_PERIOD_MS)
    {
        lastStatusMs_ = nowMs;
        printStatus();
    }
}

bool Wt901Imu::feed(uint8_t byte)
{
    if (frameLength_ == 0 && byte != FRAME_HEADER)
    {
        return false;
    }

    frame_[frameLength_++] = byte;
    if (frameLength_ < FRAME_SIZE)
    {
        return false;
    }

    uint8_t checksum = 0;
    for (size_t i = 0; i < FRAME_SIZE - 1; ++i)
    {
        checksum = static_cast<uint8_t>(checksum + frame_[i]);
    }

    if (checksum != frame_[FRAME_SIZE - 1])
    {
        ++checksumErrors_;
        resynchronize();
        return false;
    }

    ++validFrames_;
    const bool angleUpdated = decodeAngleFrame();
    frameLength_ = 0;
    return angleUpdated;
}

bool Wt901Imu::decodeAngleFrame()
{
    if (frame_[1] != ANGLE_FRAME_TYPE)
    {
        return false;
    }

    constexpr float ANGLE_SCALE = 180.0f / 32768.0f;
    orientation_.rollDegrees = readInt16(&frame_[2]) * ANGLE_SCALE;
    orientation_.pitchDegrees = readInt16(&frame_[4]) * ANGLE_SCALE;
    orientation_.yawDegrees = readInt16(&frame_[6]) * ANGLE_SCALE;
    orientation_.timestampMs = millis();
    orientation_.valid = true;
    return true;
}

void Wt901Imu::resynchronize()
{
    // Retain bytes beginning at the next possible frame header so a dropped
    // or inserted byte does not block subsequent valid packets.
    for (size_t i = 1; i < FRAME_SIZE; ++i)
    {
        if (frame_[i] == FRAME_HEADER)
        {
            const size_t remaining = FRAME_SIZE - i;
            std::memmove(frame_, &frame_[i], remaining);
            frameLength_ = remaining;
            return;
        }
    }
    frameLength_ = 0;
}

void Wt901Imu::resetParser()
{
    frameLength_ = 0;
}

void Wt901Imu::startCurrentBaud()
{
    sensorSerial_.end();
    sensorSerial_.begin(currentSensorBaud());
    resetParser();
    baudStartedAtMs_ = millis();
}

void Wt901Imu::selectNextBaud()
{
    baudIndex_ = (baudIndex_ + 1) % SENSOR_BAUD_COUNT;
    startCurrentBaud();
}

uint32_t Wt901Imu::currentSensorBaud() const
{
    return SENSOR_BAUDS[baudIndex_];
}

void Wt901Imu::printOrientation() const
{
    // WT901,time_ms,roll,pitch,yaw,status,baud,valid_frames,bad_checksums
    Serial.print("WT901,");
    Serial.print(orientation_.timestampMs);
    Serial.print(",");
    Serial.print(orientation_.rollDegrees, 3);
    Serial.print(",");
    Serial.print(orientation_.pitchDegrees, 3);
    Serial.print(",");
    Serial.print(orientation_.yawDegrees, 3);
    Serial.print(",LIVE,");
    Serial.print(currentSensorBaud());
    Serial.print(",");
    Serial.print(validFrames_);
    Serial.print(",");
    Serial.println(checksumErrors_);
}

void Wt901Imu::printStatus() const
{
    const uint32_t now = millis();
    const uint32_t age = lastValidAngleMs_ == 0
        ? UINT32_MAX
        : now - lastValidAngleMs_;
    const char* state = !baudLocked_
        ? "SEARCHING"
        : (age <= LIVE_TIMEOUT_MS ? "LIVE" : "STALE");

    // WT901_STATUS,time_ms,state,age_ms,baud,valid_frames,bad_checksums
    Serial.print("WT901_STATUS,");
    Serial.print(now);
    Serial.print(",");
    Serial.print(state);
    Serial.print(",");
    if (lastValidAngleMs_ == 0)
    {
        Serial.print(-1);
    }
    else
    {
        Serial.print(age);
    }
    Serial.print(",");
    Serial.print(currentSensorBaud());
    Serial.print(",");
    Serial.print(validFrames_);
    Serial.print(",");
    Serial.println(checksumErrors_);
}
