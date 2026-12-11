#pragma once
#include "flightdata.h"
#include "settings.h"
// Wi-Fi access point + phone-friendly page to pick the theme, units, colour bands and alarms.
// Wi-Fi is only on while the plane is disarmed and is switched off at arming (RF hygiene).
void webBegin(Settings& st, FlightData& fd);
void webLoop(bool armed);
