// Host-side tests: g++ -std=c++17 -I../src test_main.cpp ../src/crsf.cpp -o t && ./t
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "../src/ahrs.h"
#include "../src/crsf.h"

static std::vector<uint8_t> frame(uint8_t type, const std::vector<uint8_t>& payload) {
  std::vector<uint8_t> f = {crsf::SYNC_FC, (uint8_t)(payload.size() + 2), type};
  f.insert(f.end(), payload.begin(), payload.end());
  f.push_back(crsf::crc8(&f[2], payload.size() + 1));
  return f;
}

static int feedAll(crsf::Parser& p, const std::vector<uint8_t>& f) {
  int n = 0;
  for (auto b : f) n += p.feed(b, 1000);
  return n;
}

int main() {
  // CRC reference: crc8 of "123456789" with poly 0xD5 = 0xBC (DVB-S2)
  const char* s = "123456789";
  assert(crsf::crc8((const uint8_t*)s, 9) == 0xBC);

  FlightData fd;
  crsf::Parser p(fd);

  // battery 11.6 V, 14.2 A, 1320 mAh, 64 %
  assert(feedAll(p, frame(crsf::BATTERY, {0x00, 116, 0x00, 142, 0x00, 0x05, 0x28, 64})) == 1);
  assert(fabsf(fd.vbat - 11.6f) < 1e-3 && fabsf(fd.amps - 14.2f) < 1e-3 && fd.mah == 1320 && fd.battPct == 64);

  // attitude: pitch 0.0698 rad (4 deg), roll -0.2443 rad (-14 deg), yaw 5.4454 rad (312 deg)
  auto be = [](int16_t v) { return std::vector<uint8_t>{(uint8_t)(v >> 8), (uint8_t)v}; };
  std::vector<uint8_t> att;
  for (int16_t v : {(int16_t)698, (int16_t)-2443, (int16_t)-8378}) { auto b = be(v); att.insert(att.end(), b.begin(), b.end()); }
  assert(feedAll(p, frame(crsf::ATTITUDE, att)) == 1);
  assert(fabsf(fd.pitch - 4.0f) < 0.05f && fabsf(fd.roll + 14.0f) < 0.05f && fabsf(fd.yaw - 312.0f) < 0.1f);

  // link stats: uplink rssi1 -60 dBm, LQ 99, snr 9
  assert(feedAll(p, frame(crsf::LINK_STATS, {60, 0, 99, 9, 0, 6, 2, 70, 100, 8})) == 1);
  assert(fd.lq == 99 && fd.rssiDbm == -60 && fd.snr == 9);

  // flight mode, disarmed marker
  assert(feedAll(p, frame(crsf::FLIGHT_MODE, {'A', 'N', 'G', 'L', '*', 0})) == 1);
  assert(strcmp(fd.flightMode, "ANGL*") == 0 && !fd.armed);

  // RC channels: all centre (992) except throttle (ch3) at 1811 -> ~100 %
  std::vector<uint8_t> rc(22, 0);
  uint32_t bits = 0; int nb = 0, k = 0;
  for (int ch = 0; ch < 16; ch++) {
    uint32_t v = (ch == 2) ? 1811 : 992;
    bits |= v << nb; nb += 11;
    while (nb >= 8) { rc[k++] = bits & 0xFF; bits >>= 8; nb -= 8; }
  }
  assert(feedAll(p, frame(crsf::RC_CHANNELS, rc)) == 1);
  assert(fd.ch[0] > 1490 && fd.ch[0] < 1510 && fd.throttlePct >= 99);

  // corrupted frame must be rejected, parser must resync on the next one
  auto bad = frame(crsf::BATTERY, {0x00, 100, 0, 0, 0, 0, 0, 0});
  bad[5] ^= 0xFF;
  assert(feedAll(p, bad) == 0 && p.badCrc() == 1);
  std::vector<uint8_t> noise = {0x00, 0x13, 0xC8, 0xFF, 0x42};
  feedAll(p, noise);
  assert(feedAll(p, frame(crsf::BATTERY, {0x00, 120, 0, 0, 0, 0, 0, 50})) == 1 && fabsf(fd.vbat - 12.0f) < 1e-3);

  // Mahony: constant 20 deg roll tilt in accel converges
  Mahony m;
  float r = 20 * 3.14159265f / 180;
  for (int i = 0; i < 5000; i++) m.update(0, 0, 0, 0, sinf(r), cosf(r), 0.002f);
  assert(fabsf(m.rollDeg() - 20.0f) < 1.0f && fabsf(m.pitchDeg()) < 1.0f);

  // AltFilter: climbing 2 m/s
  AltFilter af;
  for (int i = 0; i <= 500; i++) af.update(100 + 2.0f * i * 0.02f, 0.02f);
  assert(fabsf(af.vs - 2.0f) < 0.2f);

  printf("all tests passed (%u good frames, %u bad crc)\n", p.goodFrames(), p.badCrc());
  return 0;
}
