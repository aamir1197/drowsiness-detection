// Host-side tests for esp32/sketch/fusion.h, including the DA2 test cases TC1-TC7.
// Build and run:  g++ -std=c++17 -Wall -Wextra -I esp32/sketch tests/firmware/test_fusion.cpp -o /tmp/t && /tmp/t
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "fusion.h"

using fusion::Alert;
using fusion::Fusion;
using fusion::Vec3;

static int failures = 0, checks = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    ++checks;                                                          \
    if (!(cond)) {                                                     \
      ++failures;                                                      \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
    }                                                                  \
  } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) <= (tol))

static const float G = 9.80665f;
static const Vec3 UPRIGHT{0, 0, G};

// Tilt for an accelerometer reading given in g on X with Z = 1 g (the Wokwi sliders).
static float tiltFromAccelX(float xg) { return fusion::angleDeg({xg * G, 0, G}, UPRIGHT); }

// Feed the fusion a constant situation for `ms` milliseconds, the way the firmware
// does: tilt every 50 ms, vision every 200 ms (5 Hz) unless the camera is gone.
static Alert run(Fusion &f, uint32_t &now, uint32_t ms, float tilt, bool eyesClosed,
                 bool cameraAlive = true) {
  const uint32_t end = now + ms;
  for (; now < end; now += 10) {
    if (now % 50 == 0) f.onTilt(now, tilt);
    if (cameraAlive && now % 200 == 0) f.onVision(now, eyesClosed, true, eyesClosed ? 0.12f : 0.31f);
  }
  return f.evaluate(now);
}

static void testAngles() {
  CHECK_NEAR(fusion::angleDeg(UPRIGHT, UPRIGHT), 0.0f, 0.05f);
  CHECK_NEAR(tiltFromAccelX(0.5f), 26.57f, 0.05f);  // tan^-1(0.5)
  CHECK_NEAR(tiltFromAccelX(0.1f), 5.71f, 0.05f);
  CHECK_NEAR(tiltFromAccelX(0.6f), 30.96f, 0.05f);
  CHECK_NEAR(fusion::angleDeg({G, 0, 0}, UPRIGHT), 90.0f, 0.05f);
  CHECK_NEAR(fusion::angleDeg({0, 0, -G}, UPRIGHT), 180.0f, 0.05f);
  CHECK(fusion::angleDeg({0, 0, 0}, UPRIGHT) == 0.0f);  // no reading: no tilt
  // A sensor mounted crooked is fine: only the change from its own upright counts.
  const Vec3 crooked{3.0f, 1.0f, 9.3f};
  CHECK_NEAR(fusion::angleDeg(crooked, crooked), 0.0f, 0.05f);
}

static void testTiltHold() {
  Fusion f;
  uint32_t t = 0;
  f.onTilt(t, 27);
  CHECK(!f.tiltAbnormal(t));
  CHECK(!f.tiltAbnormal(t + 999));
  CHECK(f.tiltAbnormal(t + 1000));
  // A glance at the mirror (0.6 s) never counts.
  Fusion g;
  t = 0;
  CHECK(run(g, t, 600, 27, false) == Alert::NORMAL);
  CHECK(run(g, t, 600, 0, false) == Alert::NORMAL);
  // Exactly at the limit is not "above" it.
  Fusion h;
  t = 0;
  CHECK(run(h, t, 2000, 15.0f, false) == Alert::NORMAL);
}

static void testVisionTimeout() {
  Fusion f;
  CHECK(!f.visionLinkOk(0));  // nothing heard yet
  f.onVision(1000, true, true, 0.1f);
  CHECK(f.eyesClosed(1000));
  CHECK(f.eyesClosed(3000));   // 2.0 s old: still trusted
  CHECK(!f.eyesClosed(3001));  // stale: ignored
  CHECK(!f.visionLinkOk(3001));
}

static void testWrapAround() {
  Fusion f;
  const uint32_t start = 0xFFFFFF00u;  // millis() rolls over after ~49 days
  f.onTilt(start, 30);
  f.onVision(start, true, true, 0.1f);
  const uint32_t later = start + 1200;  // wraps past zero
  CHECK(later < start);
  CHECK(f.tiltAbnormal(later));
  CHECK(f.visionLinkOk(later));
  CHECK(f.evaluate(later) == Alert::CRITICAL);
}

static void testOutputs() {
  auto n = fusion::outputsFor(Alert::NORMAL, 1234);
  CHECK(n.toneHz == 0 && !n.led && !n.servoSweep);
  for (Alert a : {Alert::DROWSY, Alert::TILT_WARN}) {
    for (uint32_t t : {0u, 260u, 777u}) {
      auto o = fusion::outputsFor(a, t);
      CHECK(o.toneHz == 2000 && o.led && !o.servoSweep);  // steady
    }
  }
  CHECK(fusion::outputsFor(Alert::CRITICAL, 100).toneHz == 2500);  // pulsed
  CHECK(fusion::outputsFor(Alert::CRITICAL, 300).toneHz == 0);
  CHECK(fusion::outputsFor(Alert::CRITICAL, 600).toneHz == 2500);
  CHECK(fusion::outputsFor(Alert::CRITICAL, 300).led);
  CHECK(fusion::outputsFor(Alert::CRITICAL, 0).servoDeg == 0);  // sweep 0 -> 90 -> 0
  CHECK(fusion::outputsFor(Alert::CRITICAL, 500).servoDeg == 90);
  CHECK(fusion::outputsFor(Alert::CRITICAL, 250).servoDeg == 45);
  CHECK(fusion::outputsFor(Alert::CRITICAL, 750).servoDeg == 45);
  for (uint32_t t = 0; t < 2000; t += 7) {
    const int d = fusion::outputsFor(Alert::CRITICAL, t).servoDeg;
    CHECK(d >= 0 && d <= 90);
  }
}

// The seven test cases from the DA2 test plan.
static void testCases() {
  uint32_t t;
  {  // TC1 normal: eyes open, upright
    Fusion f; t = 0;
    CHECK(run(f, t, 5000, tiltFromAccelX(0), false) == Alert::NORMAL);
  }
  {  // TC2 mild drowsiness: EAR still above 0.25 (vision says awake), ~6 deg
    Fusion f; t = 0;
    CHECK(run(f, t, 5000, tiltFromAccelX(0.1f), false) == Alert::NORMAL);
  }
  {  // TC3 sustained eye closure, upright
    Fusion f; t = 0;
    CHECK(run(f, t, 3000, 0, true) == Alert::DROWSY);
    CHECK(std::strcmp(f.cause(t), "vision") == 0);
  }
  {  // TC4 head drop ~27 deg, eyes open: TILT_WARN only after 1 s
    Fusion f; t = 0;
    CHECK(run(f, t, 900, tiltFromAccelX(0.5f), false) == Alert::NORMAL);
    CHECK(run(f, t, 300, tiltFromAccelX(0.5f), false) == Alert::TILT_WARN);
    CHECK(std::strcmp(f.cause(t), "tilt") == 0);
  }
  {  // TC5 both: eyes closed and head dropped ~31 deg
    Fusion f; t = 0;
    CHECK(run(f, t, 2000, tiltFromAccelX(0.6f), true) == Alert::CRITICAL);
    CHECK(std::strcmp(f.cause(t), "vision+tilt") == 0);
  }
  {  // TC6 camera link lost while CRITICAL: falls back to the MPU6050 alone
    Fusion f; t = 0;
    CHECK(run(f, t, 2000, tiltFromAccelX(0.6f), true) == Alert::CRITICAL);
    // Python window closed: no more vision messages.
    CHECK(run(f, t, 1500, tiltFromAccelX(0.6f), true, false) == Alert::CRITICAL);  // < 2 s
    CHECK(run(f, t, 1000, tiltFromAccelX(0.6f), true, false) == Alert::TILT_WARN); // LOST
    CHECK(!f.visionLinkOk(t));
  }
  {  // TC7 device failure is handled by the broker (Last Will), not by this logic.
     // Recovery: everything back to normal clears the alarm.
    Fusion f; t = 0;
    CHECK(run(f, t, 2000, 31, true) == Alert::CRITICAL);
    CHECK(run(f, t, 400, 0, false) == Alert::NORMAL);
  }
}

int main() {
  testAngles();
  testTiltHold();
  testVisionTimeout();
  testWrapAround();
  testOutputs();
  testCases();
  std::printf("%d/%d checks passed\n", checks - failures, checks);
  return failures ? 1 : 0;
}
