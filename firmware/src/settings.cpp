#include "settings.h"
#include <Preferences.h>

static Preferences prefs;

void settingsLoad(Settings& s) {
  prefs.begin("cockpit", true);
  if (prefs.getBytesLength("cfg") == sizeof(Settings)) prefs.getBytes("cfg", &s, sizeof(Settings));
  prefs.end();
}

void settingsSave(const Settings& s) {
  prefs.begin("cockpit", false);
  prefs.putBytes("cfg", &s, sizeof(Settings));
  prefs.end();
}
