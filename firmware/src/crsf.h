#pragma once
// Passive CRSF (Crossfire / ExpressLRS) listener.
// The module taps the serial line between receiver and flight controller with RX-only pins:
//  - FC TX -> RX line carries telemetry: attitude, battery, GPS, baro altitude, flight mode
//  - RX TX -> FC line carries RC channels + link statistics
// Nothing is transmitted, so it cannot interfere with the control link.
#include <stddef.h>
#include <stdint.h>
#include "flightdata.h"

namespace crsf {

constexpr uint8_t SYNC_FC = 0xC8;       // "flight controller" address, used as sync byte
constexpr uint8_t SYNC_RADIO = 0xEA;
constexpr uint8_t SYNC_RX = 0xEC;
constexpr uint8_t SYNC_TX_MODULE = 0xEE;

enum Type : uint8_t {
  GPS = 0x02,
  VARIO = 0x07,
  BATTERY = 0x08,
  BARO_ALT = 0x09,
  LINK_STATS = 0x14,
  RC_CHANNELS = 0x16,
  ATTITUDE = 0x1E,
  FLIGHT_MODE = 0x21,
};

uint8_t crc8(const uint8_t* data, size_t len);

class Parser {
 public:
  explicit Parser(FlightData& fd) : fd_(fd) {}
  // Feed one byte; returns true when a valid frame was decoded.
  bool feed(uint8_t b, uint32_t nowMs);
  uint32_t goodFrames() const { return good_; }
  uint32_t badCrc() const { return badCrc_; }

 private:
  void decode(uint8_t type, const uint8_t* p, uint8_t len);
  FlightData& fd_;
  uint8_t buf_[64];
  uint8_t pos_ = 0;
  uint8_t need_ = 0;
  uint32_t good_ = 0, badCrc_ = 0;
  uint32_t now_ = 0;
};

}  // namespace crsf
