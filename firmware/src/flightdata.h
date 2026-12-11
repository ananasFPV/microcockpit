#pragma once
#include <stdint.h>

// Single source of truth for everything the panel can show.
// Each field has a "source" so the UI can prefer FC data and fall back to onboard sensors.
enum class Src : uint8_t { None = 0, Onboard, Crsf, Msp };

struct FlightData {
  // attitude, deg
  float roll = 0, pitch = 0, yaw = 0;           Src attSrc = Src::None;
  // air data
  float altM = 0, vsMs = 0;                     Src altSrc = Src::None;
  float iasKmh = 0;                             Src iasSrc = Src::None;
  // GNSS
  double lat = 0, lon = 0;
  float gspdKmh = 0, courseDeg = 0, gpsAltM = 0;
  uint8_t sats = 0;                             Src gpsSrc = Src::None;
  float homeDistM = 0, homeDirDeg = 0;
  // power
  float vbat = 0, amps = 0; uint32_t mah = 0; uint8_t battPct = 0; Src batSrc = Src::None;
  // radio link (ELRS / CRSF link statistics)
  uint8_t lq = 0; int8_t rssiDbm = 0; int8_t snr = 0; uint8_t rfMode = 0; Src linkSrc = Src::None;
  // RC channels (1000..2000 us)
  uint16_t ch[16] = {0};
  uint8_t throttlePct = 0;
  // misc
  char flightMode[16] = "----";
  bool armed = false;
  uint32_t flightTimeS = 0;
  uint32_t lastCrsfMs = 0;
};
