// MicroCockpit — live glass cockpit for scale RC airplanes.
// Core 1: sensors (500 Hz) + CRSF parsing.  Core 0: display (30 fps) + web config.
#include <Arduino.h>

#include "board.h"
#include "crsf.h"
#include "flightdata.h"
#include "pfd.h"
#include "sensors.h"
#include "settings.h"
#include "webconfig.h"

static FlightData fd;
static Settings st;
static crsf::Parser tapTelemetry(fd);   // FC -> receiver line
static crsf::Parser tapLink(fd);        // receiver -> FC line
static SemaphoreHandle_t fdMutex;

static void displayTask(void*) {
  FlightData snap;
  uint32_t armedSinceMs = 0;
  for (;;) {
    xSemaphoreTake(fdMutex, portMAX_DELAY);
    if (fd.armed && !armedSinceMs) armedSinceMs = millis();
    if (fd.armed) fd.flightTimeS = (millis() - armedSinceMs) / 1000;
    snap = fd;
    xSemaphoreGive(fdMutex);
    // master caution: low battery or weak link
    bool caution = (snap.vbat > 1 && snap.vbat < st.vbatWarn * st.cells) || (snap.linkSrc == Src::Crsf && snap.lq < 50);
    digitalWrite(PIN_LED_ANNUN, caution && (millis() / 300) % 2);
    displaySetBrightness(st.brightness);
    displayRender(snap, st, millis());
    webLoop(snap.armed);
    vTaskDelay(pdMS_TO_TICKS(33));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_ANNUN, OUTPUT);
  settingsLoad(st);
  Serial1.begin(420000, SERIAL_8N1, PIN_UART1_RX, -1);   // CRSF = 420 kbaud
  Serial2.begin(420000, SERIAL_8N1, PIN_UART2_RX, -1);
  fdMutex = xSemaphoreCreateMutex();
  displayBegin();
  sensorsBegin();
  webBegin(st, fd);
  xTaskCreatePinnedToCore(displayTask, "display", 8192, nullptr, 1, nullptr, 0);
  Serial.printf("MicroCockpit on %s\n", BOARD_NAME);
}

void loop() {
  static uint32_t nextUs = 0;
  uint32_t now = micros();
  xSemaphoreTake(fdMutex, portMAX_DELAY);
  while (Serial1.available()) tapTelemetry.feed(Serial1.read(), millis());
  while (Serial2.available()) tapLink.feed(Serial2.read(), millis());
  if ((int32_t)(now - nextUs) >= 0) {
    nextUs = now + 2000;  // 500 Hz
    sensorsUpdate(fd, st, now);
  }
  xSemaphoreGive(fdMutex);
  delayMicroseconds(200);
}
