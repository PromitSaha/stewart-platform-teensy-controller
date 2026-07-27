#pragma once

#include <cstring>

struct Packet
{
    char command[32];
    char arguments[96];
    bool valid;

    Packet()
    {
        clear();
    }

    void clear()
    {
        command[0] = '\0';
        arguments[0] = '\0';
        valid = false;
    }
};