// Sensor fusion for the drowsiness detector.
//
// Plain C++ with no Arduino dependencies, so the same logic runs on the ESP32
// and in the host unit tests (tests/firmware/test_fusion.cpp).
//
// Head tilt is the angle between the current gravity vector a and the
// upright reference b recorded at start-up:
//
//   theta = acos( (a . b) / (|a| |b|) ) * 180 / pi
//
//   theta  head tilt in degrees
//   a      current accelerometer reading (ax, ay, az), m/s^2
//   b      average reading taken with the head upright, m/s^2
//   a . b  dot product: ax*bx + ay*by + az*bz
//   |a|    length of a vector: sqrt(x^2 + y^2 + z^2)
#pragma once

#include <math.h>
#include <stdint.h>

namespace fusion {

enum class Alert : uint8_t { NORMAL, DROWSY, TILT_WARN, CRITICAL };

inline const char *alertName(Alert a) {
  switch (a) {
    case Alert::DROWSY: return "DROWSY";
    case Alert::TILT_WARN: return "TILT_WARN";
    case Alert::CRITICAL: return "CRITICAL";
    default: return "NORMAL";
  }
}

struct Vec3 {
  float x, y, z;
};

inline float length(Vec3 v) { return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); }

// Angle between two vectors in degrees (0 if either is zero).
inline float angleDeg(Vec3 a, Vec3 b) {
  const float na = length(a), nb = length(b);
  if (na < 1e-6f || nb < 1e-6f) return 0.0f;
  float c = (a.x * b.x + a.y * b.y + a.z * b.z) / (na * nb);
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  return acosf(c) * 180.0f / 3.14159265f;
}

struct Config {
  float tiltLimitDeg = 15.0f;     // tilt above this is abnormal...
  uint32_t tiltHoldMs = 1000;     // ...once it has lasted this long
  uint32_t visionTimeoutMs = 2000;// no camera message for this long = link LOST
};

// Holds the latest input from each sensor and decides the alert state.
// All times are milliseconds from millis(); unsigned subtraction handles wrap-around.
class Fusion {
 public:
  explicit Fusion(Config cfg = Config()) : cfg_(cfg) {}

  // A message arrived on .../vision.
  void onVision(uint32_t now, bool drowsy, bool face, float ear) {
    visionDrowsy_ = drowsy;
    face_ = face;
    ear_ = ear;
    lastVisionMs_ = now;
    haveVision_ = true;
  }

  // A new tilt angle was computed from the MPU6050.
  void onTilt(uint32_t now, float tiltDeg) {
    tiltDeg_ = tiltDeg;
    if (tiltDeg > cfg_.tiltLimitDeg) {
      if (!over_) {
        over_ = true;
        overSinceMs_ = now;
      }
    } else {
      over_ = false;
    }
  }

  bool visionLinkOk(uint32_t now) const {
    return haveVision_ && (uint32_t)(now - lastVisionMs_) <= cfg_.visionTimeoutMs;
  }

  // Stale vision is ignored: a lost camera link never counts as "eyes closed".
  bool eyesClosed(uint32_t now) const { return visionLinkOk(now) && visionDrowsy_; }

  bool tiltAbnormal(uint32_t now) const {
    return over_ && (uint32_t)(now - overSinceMs_) >= cfg_.tiltHoldMs;
  }

  Alert evaluate(uint32_t now) const {
    const bool eyes = eyesClosed(now), head = tiltAbnormal(now);
    if (eyes && head) return Alert::CRITICAL;
    if (eyes) return Alert::DROWSY;
    if (head) return Alert::TILT_WARN;
    return Alert::NORMAL;
  }

  // What triggered the current state: "vision", "tilt", "vision+tilt" or "none".
  const char *cause(uint32_t now) const {
    const bool eyes = eyesClosed(now), head = tiltAbnormal(now);
    if (eyes && head) return "vision+tilt";
    if (eyes) return "vision";
    if (head) return "tilt";
    return "none";
  }

  float ear() const { return ear_; }
  bool face() const { return face_; }
  bool visionDrowsy() const { return visionDrowsy_; }
  float tilt() const { return tiltDeg_; }
  const Config &config() const { return cfg_; }

 private:
  Config cfg_;
  bool haveVision_ = false, visionDrowsy_ = false, face_ = false, over_ = false;
  float ear_ = 0.0f, tiltDeg_ = 0.0f;
  uint32_t lastVisionMs_ = 0, overSinceMs_ = 0;
};

// What the buzzer, LED and servo should be doing at time `now`.
struct Outputs {
  uint16_t toneHz;  // 0 = buzzer silent
  bool led;
  bool servoSweep;
  int servoDeg;     // 0..90
};

inline Outputs outputsFor(Alert a, uint32_t now) {
  Outputs o{0, false, false, 0};
  switch (a) {
    case Alert::DROWSY:
    case Alert::TILT_WARN:
      o.toneHz = 2000;  // steady warning tone
      o.led = true;
      break;
    case Alert::CRITICAL: {
      o.toneHz = ((now / 250) % 2 == 0) ? 2500 : 0;  // pulsed: 250 ms on, 250 ms off
      o.led = true;
      o.servoSweep = true;
      const uint32_t t = now % 1000;  // 0 -> 90 -> 0 degrees every second
      o.servoDeg = (int)(t < 500 ? t * 90 / 500 : (1000 - t) * 90 / 500);
      break;
    }
    default:
      break;
  }
  return o;
}

}  // namespace fusion
