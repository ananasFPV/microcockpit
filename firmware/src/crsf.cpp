#include "crsf.h"
#include <string.h>

namespace crsf {

uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
  }
  return crc;
}

static inline int32_t be32(const uint8_t* p) { return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]); }
static inline int16_t be16(const uint8_t* p) { return (int16_t)((uint16_t)p[0] << 8 | p[1]); }
static inline uint16_t ube16(const uint8_t* p) { return (uint16_t)((uint16_t)p[0] << 8 | p[1]); }
static inline uint32_t be24(const uint8_t* p) { return (uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2]; }

bool Parser::feed(uint8_t b, uint32_t nowMs) {
  now_ = nowMs;
  if (pos_ == 0) {
    if (b == SYNC_FC || b == SYNC_RADIO || b == SYNC_RX || b == SYNC_TX_MODULE) buf_[pos_++] = b;
    return false;
  }
  if (pos_ == 1) {
    if (b < 2 || b > 62) { pos_ = 0; return false; }  // invalid length -> resync
    need_ = b;
    buf_[pos_++] = b;
    return false;
  }
  buf_[pos_++] = b;
  if (pos_ < (uint8_t)(need_ + 2)) return false;
  // frame complete: [sync][len][type][payload...][crc]; CRC covers type+payload
  pos_ = 0;
  const uint8_t* body = &buf_[2];
  uint8_t bodyLen = need_ - 1;
  if (crc8(body, bodyLen) != buf_[need_ + 1]) { badCrc_++; return false; }
  decode(body[0], body + 1, bodyLen - 1);
  good_++;
  fd_.lastCrsfMs = now_;
  return true;
}

void Parser::decode(uint8_t type, const uint8_t* p, uint8_t len) {
  switch (type) {
    case GPS:
      if (len < 15) return;
      fd_.lat = be32(p) / 1e7;
      fd_.lon = be32(p + 4) / 1e7;
      fd_.gspdKmh = ube16(p + 8) / 10.0f;
      fd_.courseDeg = ube16(p + 10) / 100.0f;
      fd_.gpsAltM = (float)ube16(p + 12) - 1000.0f;
      fd_.sats = p[14];
      fd_.gpsSrc = Src::Crsf;
      break;
    case VARIO:
      if (len < 2) return;
      fd_.vsMs = be16(p) / 100.0f;
      break;
    case BATTERY:
      if (len < 8) return;
      fd_.vbat = ube16(p) / 10.0f;
      fd_.amps = ube16(p + 2) / 10.0f;
      fd_.mah = be24(p + 4);
      fd_.battPct = p[7];
      fd_.batSrc = Src::Crsf;
      break;
    case BARO_ALT: {
      if (len < 2) return;
      uint16_t raw = ube16(p);
      // bit15 set -> metres, else decimetres with 10000 offset (CRSF spec)
      fd_.altM = (raw & 0x8000) ? (float)(raw & 0x7FFF) : (raw - 10000) / 10.0f;
      if (len >= 3) fd_.vsMs = (int8_t)p[2] / 10.0f;  // coarse vario (ELRS packs it here)
      fd_.altSrc = Src::Crsf;
      break;
    }
    case LINK_STATS:
      if (len < 10) return;
      fd_.rssiDbm = -(int8_t)p[0];
      fd_.lq = p[2];
      fd_.snr = (int8_t)p[3];
      fd_.rfMode = p[5];
      fd_.linkSrc = Src::Crsf;
      break;
    case RC_CHANNELS: {
      if (len < 22) return;
      // 16 channels x 11 bit, little endian packed
      uint32_t bits = 0; int nb = 0, ch = 0;
      for (int i = 0; i < 22 && ch < 16; i++) {
        bits |= (uint32_t)p[i] << nb; nb += 8;
        while (nb >= 11 && ch < 16) {
          uint16_t v = bits & 0x7FF; bits >>= 11; nb -= 11;
          fd_.ch[ch++] = (uint16_t)(988 + (v - 172) * 1024 / 1639);  // 172..1811 -> ~988..2012 us
        }
      }
      int thr = ((int)fd_.ch[2] - 1000) / 10;
      fd_.throttlePct = (uint8_t)(thr < 0 ? 0 : thr > 100 ? 100 : thr);
      break;
    }
    case ATTITUDE:
      if (len < 6) return;
      // radians * 10000; CRSF order: pitch, roll, yaw
      fd_.pitch = be16(p) / 10000.0f * 57.29578f;
      fd_.roll = be16(p + 2) / 10000.0f * 57.29578f;
      fd_.yaw = be16(p + 4) / 10000.0f * 57.29578f;
      if (fd_.yaw < 0) fd_.yaw += 360.0f;
      fd_.attSrc = Src::Crsf;
      break;
    case FLIGHT_MODE: {
      size_t n = 0;
      while (n < len && n < sizeof(fd_.flightMode) - 1 && p[n]) { fd_.flightMode[n] = (char)p[n]; n++; }
      fd_.flightMode[n] = 0;
      // Betaflight/INAV append '*' when disarmed
      fd_.armed = !(n > 0 && fd_.flightMode[n - 1] == '*');
      break;
    }
    default:
      break;
  }
}

}  // namespace crsf
