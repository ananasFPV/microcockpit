// Instrument rendering on a 320x170 ST7789 with a full-frame sprite (double buffer in PSRAM).
// Layouts mirror ui/screens.py, which is the reference design.
#include "pfd.h"

#include <Arduino.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <math.h>

#include "board.h"

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 panel_;
  lgfx::Bus_SPI bus_;
 public:
  LGFX() {
    auto b = bus_.config();
    b.spi_host = SPI2_HOST; b.spi_mode = 0; b.freq_write = 80000000; b.freq_read = 16000000;
    b.pin_sclk = PIN_LCD_SCLK; b.pin_mosi = PIN_LCD_MOSI; b.pin_miso = -1; b.pin_dc = PIN_LCD_DC;
    b.dma_channel = SPI_DMA_CH_AUTO;
    bus_.config(b); panel_.setBus(&bus_);
    auto p = panel_.config();
    p.pin_cs = PIN_LCD_CS; p.pin_rst = PIN_LCD_RST; p.pin_busy = -1;
    p.panel_width = 170; p.panel_height = 320; p.offset_x = LCD_OFFSET_X; p.offset_y = LCD_OFFSET_Y;
    p.invert = true; p.rgb_order = false; p.readable = false;
    panel_.config(p);
    setPanel(&panel_);
  }
};

static LGFX lcd;
static LGFX_Sprite fb(&lcd);
static constexpr int W = 320, H = 170;

static uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return lgfx::color565(r, g, b); }
static const uint16_t WHITE = 0xFFFF, BLACK = 0x0000;
static uint16_t YEL, SKY_T, SKY_B, GND_T, GND_B, TAPE, MAG, GRN, AMB, CYAN, LBL;

void displayBegin() {
  ledcAttach(PIN_LCD_BL, BL_PWM_FREQ_HZ, BL_PWM_BITS);
  lcd.init();
  lcd.setRotation(1);
  fb.setPsram(true);
  fb.setColorDepth(16);
  fb.createSprite(W, H);
  YEL = rgb(255, 214, 0); SKY_T = rgb(18, 80, 170); SKY_B = rgb(70, 170, 230); GND_T = rgb(150, 95, 40);
  GND_B = rgb(90, 55, 25); TAPE = rgb(20, 22, 28); MAG = rgb(235, 60, 235); GRN = rgb(80, 230, 110);
  AMB = rgb(255, 170, 0); CYAN = rgb(60, 230, 255); LBL = rgb(150, 200, 255);
  displaySetBrightness(100);
}

void displaySetBrightness(uint8_t pct) {
  ledcWrite(PIN_LCD_BL, (uint32_t)pct * ((1 << BL_PWM_BITS) - 1) / 100);
}

static void rotPt(float x, float y, float cx, float cy, float ca, float sa, float& ox, float& oy) {
  float dx = x - cx, dy = y - cy;
  ox = cx + dx * ca - dy * sa;
  oy = cy + dx * sa + dy * ca;
}

// ---------------------------------------------------------------- Glass PFD
static void drawAttitude(const FlightData& fd, int x0, int y0, int x1, int y1) {
  const float cx = (x0 + x1) / 2.0f, cy = (y0 + y1) / 2.0f + 2;
  const float ppd = 2.6f;
  const float r = -fd.roll * DEG_TO_RAD;
  const float ca = cosf(r), sa = sinf(r);
  fb.setClipRect(x0, y0, x1 - x0, y1 - y0);
  // horizon: fill each column above/below the rotated horizon line (fast and exact)
  const float hy = cy + fd.pitch * ppd;
  const float slope = tanf(r);
  for (int x = x0; x < x1; x++) {
    float yh = hy + (x - cx) * slope;
    int yi = (int)yh;
    if (yi > y0) fb.drawFastVLine(x, y0, min(yi, y1) - y0, SKY_B);
    if (yi < y1) fb.drawFastVLine(x, max(yi, y0), y1 - max(yi, y0), GND_T);
  }
  float ax, ay, bx, by;
  rotPt(cx - 400, hy, cx, cy, ca, sa, ax, ay); rotPt(cx + 400, hy, cx, cy, ca, sa, bx, by);
  fb.drawLine(ax, ay, bx, by, WHITE);
  // pitch ladder
  fb.setTextColor(WHITE); fb.setTextDatum(middle_center); fb.setFont(&fonts::Font0);
  for (int d = -30; d <= 30; d += 5) {
    if (d == 0) continue;
    float y = hy - d * ppd;
    if (fabsf(y - cy) > 48) continue;
    float half = (d % 10 == 0) ? 18 : 8;
    rotPt(cx - half, y, cx, cy, ca, sa, ax, ay); rotPt(cx + half, y, cx, cy, ca, sa, bx, by);
    fb.drawLine(ax, ay, bx, by, WHITE);
    if (d % 10 == 0) {
      float tx, ty; rotPt(cx - half - 8, y, cx, cy, ca, sa, tx, ty); fb.drawNumber(abs(d), tx, ty);
      rotPt(cx + half + 8, y, cx, cy, ca, sa, tx, ty); fb.drawNumber(abs(d), tx, ty);
    }
  }
  // roll scale
  const int R = 56;
  for (int a : {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60}) {
    float ar = (a - 90) * DEG_TO_RAD; int l = (a % 30 == 0) ? 7 : 4;
    fb.drawLine(cx + R * cosf(ar), cy + R * sinf(ar), cx + (R + l) * cosf(ar), cy + (R + l) * sinf(ar), WHITE);
  }
  fb.drawArc(cx, cy, R, R, 210, 330, WHITE);
  float p1x, p1y, p2x, p2y, p3x, p3y;
  rotPt(cx, cy - R + 1, cx, cy, ca, sa, p1x, p1y); rotPt(cx - 4, cy - R + 8, cx, cy, ca, sa, p2x, p2y); rotPt(cx + 4, cy - R + 8, cx, cy, ca, sa, p3x, p3y);
  fb.fillTriangle(p1x, p1y, p2x, p2y, p3x, p3y, WHITE);
  fb.clearClipRect();
  // fixed aircraft symbol
  for (int s : {-1, 1}) {
    fb.fillRect(cx + (s < 0 ? -34 : 12), cy, 22, 3, YEL);
    fb.fillRect(cx + (s < 0 ? -15 : 12), cy, 3, 7, YEL);
  }
  fb.fillTriangle(cx, cy, cx - 9, cy + 6, cx + 9, cy + 6, YEL);
}

static void drawTape(int x0, int x1, int y0, int y1, float val, float pxPerUnit, int minor, int major, bool left, const char* label) {
  fb.fillRect(x0, y0, x1 - x0, y1 - y0, TAPE);
  const float cy = (y0 + y1) / 2.0f + 2;
  fb.setFont(&fonts::Font0); fb.setTextColor(WHITE);
  fb.setTextDatum(left ? middle_right : middle_left);
  int lo = (int)(val - (cy - y0) / pxPerUnit) / minor * minor - minor;
  for (int v = lo; v < val + (y1 - cy) / pxPerUnit + minor; v += minor) {
    float y = cy - (v - val) * pxPerUnit;
    if (y < y0 + 3 || y > y1 - 3) continue;
    int len = (v % major == 0) ? 7 : 4;
    if (left) fb.drawFastHLine(x1 - len, y, len, WHITE); else fb.drawFastHLine(x0, y, len, WHITE);
    if (v % major == 0) fb.drawNumber(v, left ? x1 - 9 : x0 + 9, y);
  }
  // readout box
  fb.fillRect(x0, cy - 9, x1 - x0 - 4, 18, BLACK);
  fb.drawRect(x0, cy - 9, x1 - x0 - 4, 18, WHITE);
  fb.setFont(&fonts::FreeSansBold9pt7b); fb.setTextDatum(middle_center);
  fb.drawNumber(lroundf(val), (x0 + x1 - 4) / 2, cy);
  fb.setFont(&fonts::Font0); fb.setTextColor(LBL); fb.setTextDatum(top_left);
  fb.drawString(label, x0 + 2, y0 - 10);
}

static void drawHeading(float hdg, int x0, int x1, int y0, int y1) {
  fb.fillRect(x0, y0, x1 - x0, y1 - y0, TAPE);
  float cx = (x0 + x1) / 2.0f;
  fb.setFont(&fonts::Font0); fb.setTextDatum(top_center);
  for (int h = (int)hdg - 50; h <= hdg + 50; h++) {
    if (h % 5) continue;
    float x = cx + (h - hdg) * 2.0f;
    if (x < x0 + 4 || x > x1 - 4) continue;
    int hh = (h + 360) % 360;
    fb.drawFastVLine(x, y0, hh % 10 == 0 ? 5 : 3, WHITE);
    if (hh % 30 == 0) {
      static const char* c[] = {"N", "3", "6", "E", "12", "15", "S", "21", "24", "W", "30", "33"};
      fb.setTextColor(hh % 90 == 0 ? YEL : WHITE);
      fb.drawString(c[hh / 30], x, y0 + 7);
    }
  }
  fb.fillRect(cx - 12, y0 - 1, 24, 12, BLACK); fb.drawRect(cx - 12, y0 - 1, 24, 12, WHITE);
  char b[5]; snprintf(b, sizeof b, "%03d", ((int)lroundf(hdg) + 360) % 360);
  fb.setTextColor(WHITE); fb.setTextDatum(middle_center); fb.drawString(b, cx, y0 + 5);
}

static void drawStatusBar(const FlightData& fd, const Settings& st) {
  fb.fillRect(0, 0, W, 13, rgb(10, 12, 16));
  fb.setFont(&fonts::Font0); fb.setTextDatum(top_left);
  char b[24];
  bool low = fd.vbat > 0 && fd.vbat < st.vbatWarn * st.cells;
  fb.setTextColor(low ? AMB : GRN); snprintf(b, sizeof b, "%.1fV", fd.vbat); fb.drawString(b, 4, 3);
  fb.setTextColor(WHITE); snprintf(b, sizeof b, "%.1fA", fd.amps); fb.drawString(b, 38, 3);
  snprintf(b, sizeof b, "%lumAh", (unsigned long)fd.mah); fb.drawString(b, 70, 3);
  snprintf(b, sizeof b, "THR %u%%", fd.throttlePct); fb.drawString(b, 122, 3);
  fb.setTextColor(fd.lq > 70 ? GRN : AMB); snprintf(b, sizeof b, "LQ %u", fd.lq); fb.drawString(b, 172, 3);
  fb.setTextColor(fd.sats >= 6 ? GRN : AMB); snprintf(b, sizeof b, "SAT %u", fd.sats); fb.drawString(b, 208, 3);
  fb.setTextColor(YEL); snprintf(b, sizeof b, "T %02lu:%02lu", (unsigned long)fd.flightTimeS / 60, (unsigned long)fd.flightTimeS % 60);
  fb.drawString(b, 250, 3);
}

static void renderGlass(const FlightData& fd, const Settings& st) {
  fb.fillScreen(BLACK);
  drawAttitude(fd, 52, 16, 268, 148);
  float spd = fd.iasSrc != Src::None ? fd.iasKmh : fd.gspdKmh;
  if (!st.metric) spd *= 0.539957f;
  float alt = st.metric ? fd.altM : fd.altM * 3.28084f;
  drawTape(4, 46, 16, 148, spd, 2.1f, 5, 10, true, st.metric ? "IAS km/h" : "IAS kt");
  drawTape(272, 314, 16, 148, alt, 1.05f, 10, 20, false, st.metric ? "ALT m" : "ALT ft");
  // vertical speed trend bar
  int vy = constrain((int)(fd.vsMs * 9), -60, 60);
  fb.fillRect(269, vy > 0 ? 84 - vy : 84, 2, abs(vy), MAG);
  drawHeading(fd.yaw, 52, 268, 150, 168);
  drawStatusBar(fd, st);
  fb.fillRect(4, 150, 42, 18, TAPE); fb.fillRect(272, 150, 42, 18, TAPE);
  fb.setTextColor(LBL); fb.setTextDatum(top_left); fb.drawString("HOME", 6, 151);
  char b[12]; snprintf(b, sizeof b, "%.0fm", fd.homeDistM); fb.setTextColor(CYAN); fb.drawString(b, 6, 159);
  fb.setTextColor(LBL); fb.drawString(fd.flightMode, 274, 151);
}

// ---------------------------------------------------------------- Classic six-pack
static void dial(int cx, int cy, int r, float frac, float a0, float a1, const char* title) {
  fb.fillCircle(cx, cy, r + 2, rgb(70, 70, 72)); fb.fillCircle(cx, cy, r, rgb(18, 18, 18));
  for (int i = 0; i <= 12; i++) {
    float a = (a0 + (a1 - a0) * i / 12 - 90) * DEG_TO_RAD; int l = (i % 2) ? 3 : 6;
    fb.drawLine(cx + (r - 1) * cosf(a), cy + (r - 1) * sinf(a), cx + (r - 1 - l) * cosf(a), cy + (r - 1 - l) * sinf(a), WHITE);
  }
  fb.setFont(&fonts::Font0); fb.setTextColor(rgb(200, 200, 190)); fb.setTextDatum(middle_center);
  fb.drawString(title, cx, cy - r / 3);
  float a = (a0 + (a1 - a0) * constrain(frac, 0.0f, 1.0f) - 90) * DEG_TO_RAD;
  fb.drawWideLine(cx, cy, cx + (r - 6) * cosf(a), cy + (r - 6) * sinf(a), 2.2f, WHITE);
  fb.fillCircle(cx, cy, 3, rgb(40, 40, 40));
}

static void renderSixPack(const FlightData& fd, const Settings& st) {
  fb.fillScreen(rgb(34, 36, 38));
  const int R = 38, xs[3] = {53, 160, 267}, ys[2] = {44, 126};
  float spd = fd.iasSrc != Src::None ? fd.iasKmh : fd.gspdKmh;
  dial(xs[0], ys[0], R, spd / 140.0f, -150, 150, "AIRSPEED");
  // attitude ball
  fb.setClipRect(xs[1] - R, ys[0] - R, 2 * R, 2 * R);
  drawAttitude(fd, xs[1] - R, ys[0] - R, xs[1] + R, ys[0] + R);
  fb.clearClipRect();
  dial(xs[2], ys[0], R, fmodf(fd.altM, 100) / 100.0f, 0, 360, "ALT");
  dial(xs[0], ys[1], R, 0.5f + fd.roll / 90.0f, -60, 60, "TURN");
  dial(xs[1], ys[1], R, fd.yaw / 360.0f, 0, 360, "HDG");
  dial(xs[2], ys[1], R, 0.5f + fd.vsMs / 20.0f, -165, 165, "CLIMB");
}

static void renderBig(const FlightData& fd, const Settings& st) {
  fb.fillScreen(BLACK);
  fb.setTextDatum(middle_center);
  fb.setFont(&fonts::FreeSansBold24pt7b);
  char b[16];
  snprintf(b, sizeof b, "%.0f", fd.iasSrc != Src::None ? fd.iasKmh : fd.gspdKmh); fb.setTextColor(WHITE); fb.drawString(b, 80, 70);
  snprintf(b, sizeof b, "%.0f", fd.altM); fb.drawString(b, 240, 70);
  fb.setFont(&fonts::FreeSans9pt7b); fb.setTextColor(LBL); fb.drawString("km/h", 80, 110); fb.drawString("m", 240, 110);
  drawStatusBar(fd, st);
}

void displayRender(const FlightData& fd, const Settings& st, uint32_t nowMs) {
  switch (st.theme) {
    case Theme::ClassicSixPack: renderSixPack(fd, st); break;
    case Theme::BigNumbers: renderBig(fd, st); break;
    case Theme::Warbird:  // TODO: radium-style art from ui/screens.py::warbird
    case Theme::GlassPfd:
    default: renderGlass(fd, st); break;
  }
  // link-loss overlay: blinking red frame if no CRSF for 1 s while a link was seen
  if (fd.linkSrc == Src::Crsf && nowMs - fd.lastCrsfMs > 1000 && (nowMs / 400) % 2) {
    fb.drawRect(0, 0, W, H, TFT_RED); fb.drawRect(1, 1, W - 2, H - 2, TFT_RED);
  }
  fb.pushSprite(0, 0);
}
