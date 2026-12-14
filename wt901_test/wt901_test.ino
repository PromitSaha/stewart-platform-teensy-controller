#include <Arduino.h>

#include <cstring>

namespace
{
constexpr uint8_t FRAME_HEADER = 0x55;
constexpr uint8_t ANGLE_FRAME_TYPE = 0x53;
constexpr size_t FRAME_SIZE = 11;
constexpr uint32_t USB_BAUD = 115200;
constexpr uint32_t OUTPUT_PERIOD_US = 20000; // At most 50 Hz to the PC.
constexpr uint32_t STATUS_PERIOD_MS = 250;
constexpr uint32_t LIVE_TIMEOUT_MS = 250;
constexpr uint32_t REDETECT_TIMEOUT_MS = 2000;
constexpr uint32_t BAUD_PROBE_TIME_MS = 1500;

// WT901 default is commonly 9600. Auto-detection also supports configurations
// typically used for 50-200 Hz output.
constexpr uint32_t SENSOR_BAUDS[] = {
    115200, 9600, 57600, 38400, 19200, 4800, 230400
};
constexpr size_t SENSOR_BAUD_COUNT =
    sizeof(SENSOR_BAUDS) / sizeof(SENSOR_BAUDS[0]);

struct Orientation
{
    float rollDegrees = 0.0f;
    float pitchDegrees = 0.0f;
    float yawDegrees = 0.0f;
    uint32_t timestampMs = 0;
    bool valid = false;
};

class WitFrameParser
{
public:
    bool feed(uint8_t byte)
    {
        if (length_ == 0 && byte != FRAME_HEADER)
        {
            return false;
        }

        frame_[length_++] = byte;
        if (length_ < FRAME_SIZE)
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
        length_ = 0;
        return angleUpdated;
    }

    void reset()
    {
        length_ = 0;
    }

    const Orientation& orientation() const
    {
        return orientation_;
    }

    uint32_t validFrames() const
    {
        return validFrames_;
    }

    uint32_t checksumErrors() const
    {
        return checksumErrors_;
    }

private:
    static int16_t readInt16(const uint8_t* bytes)
    {
        return static_cast<int16_t>(
            static_cast<uint16_t>(bytes[0]) |
            (static_cast<uint16_t>(bytes[1]) << 8));
    }

    bool decodeAngleFrame()
    {
        if (frame_[1] != ANGLE_FRAME_TYPE)
        {
            return false;
        }

        constexpr float scale = 180.0f / 32768.0f;
        orientation_.rollDegrees = readInt16(&frame_[2]) * scale;
        orientation_.pitchDegrees = readInt16(&frame_[4]) * scale;
        orientation_.yawDegrees = readInt16(&frame_[6]) * scale;
        orientation_.timestampMs = millis();
        orientation_.valid = true;
        return true;
    }

    void resynchronize()
    {
        // Preserve bytes beginning with the next possible header. This lets
        // the parser recover without blocking when bytes are dropped or added.
        for (size_t i = 1; i < FRAME_SIZE; ++i)
        {
            if (frame_[i] == FRAME_HEADER)
            {
                const size_t remaining = FRAME_SIZE - i;
                std::memmove(frame_, &frame_[i], remaining);
                length_ = remaining;
                return;
            }
        }

        length_ = 0;
    }

    uint8_t frame_[FRAME_SIZE]{};
    size_t length_ = 0;
    uint32_t validFrames_ = 0;
    uint32_t checksumErrors_ = 0;
    Orientation orientation_{};
};

WitFrameParser parser;
size_t baudIndex = 0;
uint32_t baudStartedAtMs = 0;
uint32_t lastValidAngleMs = 0;
uint32_t lastOutputUs = 0;
uint32_t lastStatusMs = 0;
bool baudLocked = false;

uint32_t currentSensorBaud()
{
    return SENSOR_BAUDS[baudIndex];
}

void startCurrentBaud()
{
    Serial5.end();
    Serial5.begin(currentSensorBaud());
    parser.reset();
    baudStartedAtMs = millis();
}

void selectNextBaud()
{
    baudIndex = (baudIndex + 1) % SENSOR_BAUD_COUNT;
    startCurrentBaud();
}

void printOrientation()
{
    const Orientation& value = parser.orientation();

    // Format:
    // WT901,time_ms,roll,pitch,yaw,status,baud,valid_frames,bad_checksums
    Serial.print("WT901,");
    Serial.print(value.timestampMs);
    Serial.print(",");
    Serial.print(value.rollDegrees, 3);
    Serial.print(",");
    Serial.print(value.pitchDegrees, 3);
    Serial.print(",");
    Serial.print(value.yawDegrees, 3);
    Serial.print(",LIVE,");
    Serial.print(currentSensorBaud());
    Serial.print(",");
    Serial.print(parser.validFrames());
    Serial.print(",");
    Serial.println(parser.checksumErrors());
}

void printStatus()
{
    const uint32_t now = millis();
    const uint32_t age = lastValidAngleMs == 0
        ? UINT32_MAX
        : now - lastValidAngleMs;
    const char* state = !baudLocked
        ? "SEARCHING"
        : (age <= LIVE_TIMEOUT_MS ? "LIVE" : "STALE");

    // Format:
    // WT901_STATUS,time_ms,state,age_ms,baud,valid_frames,bad_checksums
    Serial.print("WT901_STATUS,");
    Serial.print(now);
    Serial.print(",");
    Serial.print(state);
    Serial.print(",");
    if (lastValidAngleMs == 0)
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
    Serial.print(parser.validFrames());
    Serial.print(",");
    Serial.println(parser.checksumErrors());
}
}

void setup()
{
    Serial.begin(USB_BAUD);
    while (!Serial && millis() < 5000)
    {
    }

    // Serial5 on Teensy 4.1: RX5 pin 21, TX5 pin 20.
    startCurrentBaud();

    Serial.println("# WT901 standalone test");
    Serial.println("# UART: Serial5 RX=21 TX=20");
    Serial.println("# No actuator pins are initialized or commanded");
}

void loop()
{
    while (Serial5.available() > 0)
    {
        const uint8_t byte = static_cast<uint8_t>(Serial5.read());
        if (!parser.feed(byte))
        {
            continue;
        }

        baudLocked = true;
        lastValidAngleMs = parser.orientation().timestampMs;

        const uint32_t nowUs = micros();
        if (nowUs - lastOutputUs >= OUTPUT_PERIOD_US)
        {
            lastOutputUs = nowUs;
            printOrientation();
        }
    }

    const uint32_t nowMs = millis();

    if (!baudLocked && nowMs - baudStartedAtMs >= BAUD_PROBE_TIME_MS)
    {
        selectNextBaud();
    }
    else if (baudLocked &&
             nowMs - lastValidAngleMs >= REDETECT_TIMEOUT_MS)
    {
        baudLocked = false;
        selectNextBaud();
    }

    if (nowMs - lastStatusMs >= STATUS_PERIOD_MS)
    {
        lastStatusMs = nowMs;
        printStatus();
    }
}
