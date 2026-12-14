#pragma once
#include <string>
#include <utility>
#include <vector>
#include "types.h"

using LoggedEvent = std::pair<EventCode, uint8_t>; //code, data0

extern std::string g_calls; //names of the stubbed firmware functions called, each followed by a space
extern std::vector<LoggedEvent> g_events;
