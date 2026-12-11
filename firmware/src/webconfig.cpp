#include "webconfig.h"

#include <ArduinoJson.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WiFi.h>

static WebServer server(80);
static Settings* S = nullptr;
static FlightData* F = nullptr;
static bool wifiOn = false;

static void sendState() {
  JsonDocument d;
  d["theme"] = (int)S->theme; d["source"] = (int)S->source; d["metric"] = S->metric;
  d["brightness"] = S->brightness; d["cells"] = S->cells; d["vbatWarn"] = S->vbatWarn;
  d["vso"] = S->vsoAsiKmh; d["vfe"] = S->vfeKmh; d["vno"] = S->vnoKmh; d["vne"] = S->vneKmh;
  d["pitchTrim"] = S->mountPitchTrim / 10.0;
  JsonObject live = d["live"].to<JsonObject>();
  live["roll"] = F->roll; live["pitch"] = F->pitch; live["alt"] = F->altM; live["vbat"] = F->vbat; live["lq"] = F->lq;
  String out; serializeJson(d, out);
  server.send(200, "application/json", out);
}

static void applyState() {
  JsonDocument d;
  if (deserializeJson(d, server.arg("plain"))) { server.send(400, "text/plain", "bad json"); return; }
  if (d["theme"].is<int>()) S->theme = (Theme)(int)d["theme"];
  if (d["source"].is<int>()) S->source = (DataSource)(int)d["source"];
  if (d["metric"].is<bool>()) S->metric = d["metric"];
  if (d["brightness"].is<int>()) S->brightness = constrain((int)d["brightness"], 5, 100);
  if (d["cells"].is<int>()) S->cells = constrain((int)d["cells"], 1, 6);
  if (d["vbatWarn"].is<float>()) S->vbatWarn = d["vbatWarn"];
  if (d["vso"].is<float>()) S->vsoAsiKmh = d["vso"];
  if (d["vfe"].is<float>()) S->vfeKmh = d["vfe"];
  if (d["vno"].is<float>()) S->vnoKmh = d["vno"];
  if (d["vne"].is<float>()) S->vneKmh = d["vne"];
  if (d["pitchTrim"].is<float>()) S->mountPitchTrim = (int16_t)((float)d["pitchTrim"] * 10);
  settingsSave(*S);
  sendState();
}

void webBegin(Settings& st, FlightData& fd) {
  S = &st; F = &fd;
  LittleFS.begin(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(st.wifiSsid, st.wifiPass);
  wifiOn = true;
  server.on("/api/state", HTTP_GET, sendState);
  server.on("/api/state", HTTP_POST, applyState);
  server.serveStatic("/", LittleFS, "/index.html");
  server.begin();
}

void webLoop(bool armed) {
  if (armed && wifiOn) { server.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); wifiOn = false; return; }
  if (wifiOn) server.handleClient();
}
