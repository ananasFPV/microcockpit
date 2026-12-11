#pragma once
#include <stdint.h>

enum class Theme : uint8_t { GlassPfd = 0, ClassicSixPack = 1, Warbird = 2, BigNumbers = 3 };
enum class DataSource : uint8_t { Auto = 0, OnboardOnly = 1, CrsfOnly = 2 };

struct Settings {
  Theme theme = Theme::GlassPfd;
  DataSource source = DataSource::Auto;
  bool metric = true;            // km/h + m, else kt + ft
  uint8_t brightness = 100;      // %
  float vbatWarn = 3.5f;         // V per cell -> annunciator
  uint8_t cells = 3;
  float vsoAsiKmh = 30, vfeKmh = 45, vnoKmh = 95, vneKmh = 120;  // speed-tape colour bands
  int16_t mountPitchTrim = 0;    // deci-degrees, panel installed tilted
  bool swapRollSign = false;
  char wifiSsid[24] = "MicroCockpit";
  char wifiPass[24] = "cockpit123";
};

void settingsLoad(Settings& s);
void settingsSave(const Settings& s);
