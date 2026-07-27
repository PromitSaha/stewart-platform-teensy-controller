#pragma once

#include <cstddef>

class ArgumentParser
{
public:
    explicit ArgumentParser(const char* arguments);

    bool getInt(int& value);
    bool getFloat(float& value);
    bool getString(char* buffer, size_t bufferSize);

    void reset();

private:
    const char* start;
    const char* current;

    void skipSpaces();
};
