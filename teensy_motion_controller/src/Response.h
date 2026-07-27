#pragma once

class Response
{
public:

    static void ok();

    static void error(const char* message);

    static void text(const char* message);

    static void ready();

    static void version();
};