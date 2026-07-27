#include "ArgumentParser.h"

#include <cstdlib>

ArgumentParser::ArgumentParser(const char* arguments)
    : start(arguments),
      current(arguments)
{
}

void ArgumentParser::reset()
{
    current = start;
}

void ArgumentParser::skipSpaces()
{
    while (*current == ' ')
    {
        ++current;
    }
}

bool ArgumentParser::getInt(int& value)
{
    skipSpaces();

    if (*current == '\0')
    {
        return false;
    }

    char* end = nullptr;

    long result = std::strtol(current, &end, 10);

    if (end == current)
    {
        return false;
    }

    value = static_cast<int>(result);
    current = end;

    return true;
}

bool ArgumentParser::getFloat(float& value)
{
    skipSpaces();

    if (*current == '\0')
    {
        return false;
    }

    char* end = nullptr;

    value = std::strtof(current, &end);

    if (end == current)
    {
        return false;
    }

    current = end;

    return true;
}

bool ArgumentParser::getString(char* buffer, size_t bufferSize)
{
    if (buffer == nullptr || bufferSize == 0)
    {
        return false;
    }

    skipSpaces();

    if (*current == '\0')
    {
        return false;
    }

    size_t length = 0;

    while (*current != '\0' &&
           *current != ' ' &&
           length < (bufferSize - 1))
    {
        buffer[length++] = *current++;
    }

    buffer[length] = '\0';

    return length > 0;
}