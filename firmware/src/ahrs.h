#pragma once
// Mahony complementary filter (gyro + accel), runs at 500 Hz on the onboard IMU.
// Used when no flight controller attitude is available (receiver-only planes).
#include <math.h>

class Mahony {
 public:
  float kp = 1.2f, ki = 0.02f;
  void update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    // gyro in rad/s, accel in any unit
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n > 1e-6f) {
      ax /= n; ay /= n; az /= n;
      // estimated gravity direction from quaternion
      float vx = 2 * (q1 * q3 - q0 * q2);
      float vy = 2 * (q0 * q1 + q2 * q3);
      float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
      float ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
      // ignore accel during strong manoeuvres (|a| far from 1 g) -> no horizon drift in turns
      float w = (fabsf(n / g0 - 1.0f) < 0.25f) ? 1.0f : 0.0f;
      ix += ki * ex * dt * w; iy += ki * ey * dt * w; iz += ki * ez * dt * w;
      gx += kp * ex * w + ix; gy += kp * ey * w + iy; gz += kp * ez * w + iz;
    }
    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz) * 0.5f * dt;
    q1 += (qa * gx + qc * gz - q3 * gy) * 0.5f * dt;
    q2 += (qa * gy - qb * gz + q3 * gx) * 0.5f * dt;
    q3 += (qa * gz + qb * gy - qc * gx) * 0.5f * dt;
    float r = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= r; q1 *= r; q2 *= r; q3 *= r;
  }
  float rollDeg() const { return atan2f(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)) * 57.29578f; }
  float pitchDeg() const { float s = 2 * (q0 * q2 - q3 * q1); s = s > 1 ? 1 : s < -1 ? -1 : s; return asinf(s) * 57.29578f; }
  float yawDeg() const { float y = atan2f(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)) * 57.29578f; return y < 0 ? y + 360 : y; }
  float g0 = 1.0f;  // accel magnitude at rest (units of the sensor)
 private:
  float q0 = 1, q1 = 0, q2 = 0, q3 = 0, ix = 0, iy = 0, iz = 0;
};

// Baro altitude + vertical speed: alpha-beta filter on pressure altitude
struct AltFilter {
  float alt = 0, vs = 0; bool init = false;
  void update(float meas, float dt, float a = 0.08f, float b = 0.004f) {
    if (!init) { alt = meas; init = true; return; }
    float pred = alt + vs * dt;
    float r = meas - pred;
    alt = pred + a * r;
    vs += (b / dt) * r;
  }
};
