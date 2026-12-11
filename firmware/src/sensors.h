#pragma once
#include "flightdata.h"
#include "settings.h"

bool sensorsBegin();
// call at ~500 Hz; fills attitude/alt/vbat from onboard sensors when FC data is absent
void sensorsUpdate(FlightData& fd, const Settings& st, uint32_t nowUs);
