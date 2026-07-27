#pragma once

#include <cstdint>

#include "Config.h"
#include "Packet.h"

class SerialParser {
 public:
  SerialParser() : index(0) {}

  bool read(Packet& packet);

 private:
  char buffer[MAX_COMMAND_LENGTH];
  uint16_t index;
};
