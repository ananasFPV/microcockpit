#pragma once
#include "flightdata.h"
#include "settings.h"

void displayBegin();
void displaySetBrightness(uint8_t pct);
void displayRender(const FlightData& fd, const Settings& st, uint32_t nowMs);
