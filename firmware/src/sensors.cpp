#include "sensors.h"

#include <Adafruit_BMP3XX.h>
#include <Arduino.h>
#include <Wire.h>

#include "ahrs.h"
#include "board.h"

#if IMU_QMI8658
#include <SensorQMI8658.hpp>
static SensorQMI8658 imu;
#endif

static Adafruit_BMP3XX baro;
static bool haveImu = false, haveBaro = false;
static Mahony ahrs;
static AltFilter altf;
static float groundPa = 0;
static uint32_t lastUs = 0, lastBaroMs = 0;

#if IMU_ICM42688
// minimal ICM-42688-P driver: +-16 g, +-2000 dps, 1 kHz ODR
static const uint8_t ICM_ADDR = 0x68;
static void icmWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(ICM_ADDR); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
static bool icmBegin() {
  Wire.beginTransmission(ICM_ADDR); Wire.write(0x75); Wire.endTransmission(false);
  Wire.requestFrom(ICM_ADDR, (uint8_t)1);
  if (Wire.read() != 0x47) return false;   // WHO_AM_I
  icmWrite(0x4E, 0x0F);                     // PWR_MGMT0: gyro + accel low-noise
  delay(1);
  icmWrite(0x4F, 0x06);                     // GYRO_CONFIG0: 2000 dps, 1 kHz
  icmWrite(0x50, 0x06);                     // ACCEL_CONFIG0: 16 g, 1 kHz
  return true;
}
static bool icmRead(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  Wire.beginTransmission(ICM_ADDR); Wire.write(0x1F); Wire.endTransmission(false);
  if (Wire.requestFrom(ICM_ADDR, (uint8_t)12) != 12) return false;
  int16_t v[6];
  for (int i = 0; i < 6; i++) v[i] = (int16_t)(Wire.read() << 8 | Wire.read());
  ax = v[0] / 2048.0f; ay = v[1] / 2048.0f; az = v[2] / 2048.0f;
  gx = v[3] / 16.4f * DEG_TO_RAD; gy = v[4] / 16.4f * DEG_TO_RAD; gz = v[5] / 16.4f * DEG_TO_RAD;
  return true;
}
#endif

bool sensorsBegin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
#if IMU_QMI8658
  haveImu = imu.begin(Wire, QMI8658_L_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL);
  if (haveImu) {
    imu.configAccelerometer(SensorQMI8658::ACC_RANGE_8G, SensorQMI8658::ACC_ODR_1000Hz, SensorQMI8658::LPF_MODE_0);
    imu.configGyroscope(SensorQMI8658::GYR_RANGE_1024DPS, SensorQMI8658::GYR_ODR_896_8Hz, SensorQMI8658::LPF_MODE_3);
    imu.enableAccelerometer();
    imu.enableGyroscope();
  }
#elif IMU_ICM42688
  haveImu = icmBegin();
#endif
  haveBaro = baro.begin_I2C(0x77, &Wire) || baro.begin_I2C(0x76, &Wire);
  if (haveBaro) {
    baro.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    baro.setPressureOversampling(BMP3_OVERSAMPLING_8X);
    baro.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    baro.setOutputDataRate(BMP3_ODR_50_HZ);
    // ground reference = average of first readings
    float sum = 0; int n = 0;
    for (int i = 0; i < 20; i++) { if (baro.performReading()) { sum += baro.pressure; n++; } delay(20); }
    groundPa = n ? sum / n : 101325.0f;
  }
  lastUs = micros();
  return haveImu || haveBaro;
}

void sensorsUpdate(FlightData& fd, const Settings& st, uint32_t nowUs) {
  float dt = (nowUs - lastUs) * 1e-6f;
  lastUs = nowUs;
  if (dt <= 0 || dt > 0.05f) dt = 0.002f;
  bool useOnboard = st.source != DataSource::CrsfOnly;
  bool fcAttFresh = fd.attSrc == Src::Crsf && millis() - fd.lastCrsfMs < 500;

  if (haveImu) {
    float ax, ay, az, gx, gy, gz;
    bool ok = false;
#if IMU_QMI8658
    IMUdata a, g;
    if (imu.getDataReady() && imu.getAccelerometer(a.x, a.y, a.z) && imu.getGyroscope(g.x, g.y, g.z)) {
      ax = a.x; ay = a.y; az = a.z; gx = g.x * DEG_TO_RAD; gy = g.y * DEG_TO_RAD; gz = g.z * DEG_TO_RAD; ok = true;
    }
#elif IMU_ICM42688
    ok = icmRead(ax, ay, az, gx, gy, gz);
#endif
    if (ok) {
      ahrs.update(gx, gy, gz, ax, ay, az, dt);
      if (useOnboard && (st.source == DataSource::OnboardOnly || !fcAttFresh)) {
        fd.roll = (st.swapRollSign ? -1 : 1) * ahrs.rollDeg();
        fd.pitch = ahrs.pitchDeg() - st.mountPitchTrim / 10.0f;
        if (fd.gpsSrc == Src::None) fd.yaw = ahrs.yawDeg();   // gyro-only heading drifts; GPS course preferred
        fd.attSrc = Src::Onboard;
      }
    }
  }
  if (haveBaro && millis() - lastBaroMs >= 20) {
    lastBaroMs = millis();
    if (baro.performReading()) {
      float h = 44330.0f * (1.0f - powf(baro.pressure / groundPa, 0.1903f));
      altf.update(h, 0.02f);
      if (useOnboard && (fd.altSrc != Src::Crsf || st.source == DataSource::OnboardOnly)) {
        fd.altM = altf.alt; fd.vsMs = altf.vs; fd.altSrc = Src::Onboard;
      }
    }
  }
  // battery voltage via divider when the FC does not report it
  if (fd.batSrc != Src::Crsf) {
    fd.vbat = analogReadMilliVolts(PIN_VBAT_ADC) * 11.0f / 1000.0f;
    fd.batSrc = Src::Onboard;
  }
}
