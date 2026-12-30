// Tests for as5600_angle and the guard's use of it. Run with tests/run.sh.
#include "../components/rotator_controller/as5600_angle.h"
#include "../components/rotator_controller/rotator_core.h"

#include <cmath>
#include <cstdio>

using namespace esphome::rotator_controller;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { ++failures; printf("    %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b) do { float a_ = (a), b_ = (b); if (!(std::fabs(a_ - b_) <= 0.1f)) { ++failures; \
   printf("    %s:%d: %s = %.2f, expected %.2f\n", __FILE__, __LINE__, #a, a_, b_); } } while (0)

static const uint8_t OK = AS5600_MD;

static uint16_t counts(float deg) {
   return (uint16_t) std::lround((deg - 360.0f * std::floor(deg / 360.0f)) / 360.0f * 4096.0f) & 0x0FFF;
}

static void test_angle() {
   As5600Angle a;
   CHECK(!a.valid());
   CHECK(a.status() == "No answer");
   a.feed(true, OK, 1024);
   CHECK(a.valid());
   CHECK(a.status() == "OK");
   NEAR(a.angle(), 90.0f);
   NEAR(a.azimuth(), 90.0f);
   a.feed(true, OK, 3072);          // 270 is -90
   NEAR(a.angle(), 270.0f);
   NEAR(a.azimuth(), -90.0f);
   a.feed(true, OK, 0xF000 | 1024); // The top four bits mean nothing
   NEAR(a.azimuth(), 90.0f);
}

static void test_offset_and_reverse() {
   As5600Angle a;
   a.set_offset(100.0f);
   a.feed(true, OK, 1024);
   NEAR(a.azimuth(), -170.0f);
   a.set_reversed(true);
   a.feed(true, OK, 1024);
   NEAR(a.azimuth(), 10.0f);
   NEAR(a.angle(), 90.0f);          // Always the chip's own angle
}

static void test_magnet() {
   As5600Angle a;
   a.feed(true, OK | AS5600_ML, 100);
   CHECK(a.valid());                // Weak or strong is a warning
   CHECK(a.status() == "Magnet weak");
   a.feed(true, OK | AS5600_MH, 100);
   CHECK(a.valid());
   CHECK(a.status() == "Magnet strong");
   for (int i = 0; i < 5; i++) a.feed(true, 0, 100);
   CHECK(!a.valid());
   CHECK(a.status() == "No magnet");
}

static void test_short_misses() {
   As5600Angle a;
   a.feed(false, 0, 0);
   CHECK(!a.valid());               // Never read yet, nothing to hold
   a.feed(true, OK, 1024);
   a.feed(false, 0, 0);
   a.feed(false, 0, 0);
   CHECK(a.valid());                // Two misses keep the last angle
   NEAR(a.azimuth(), 90.0f);
   a.feed(false, 0, 0);
   CHECK(!a.valid());
   CHECK(a.status() == "No answer");
   CHECK(a.errors() == 4);
   a.feed(true, OK, 1024);
   CHECK(a.valid());
}

static void test_key() {
   As5600Angle a, b;
   CHECK(a.key() != 0);             // 0 is the magnetometer
   CHECK(a.key() == b.key());
   b.set_offset(1.0f);
   CHECK(a.key() != b.key());
   As5600Angle c;
   c.set_reversed(true);
   CHECK(a.key() != c.key());
}

// Drives a RotatorGuard from a simulated shaft
struct Shaft {
   RotatorConfig cfg;
   RotatorGuard guard{cfg};
   As5600Angle enc;
   float turn{0.0f};
   bool answer{true};
   bool stuck{false};
   uint16_t raw{0};
   void tick(float speed = 0.0f) {
      turn += speed * 0.1f;
      if (!stuck) raw = counts(turn);
      enc.feed(answer, OK, raw);
      RotatorSample s;
      s.valid = enc.valid();
      s.az = enc.azimuth();
      guard.sense(0.1f, s);
      guard.track(0.1f, speed == 0.0f ? 0.0f : speed > 0 ? 1.0f : -1.0f, 0.0f);
   }
   void run(float secs, float speed = 0.0f) { for (int i = 0; i < (int) std::lround(secs * 10); i++) tick(speed); }
};

static void test_counts_turns() {
   Shaft r;
   r.run(3.0f);
   r.guard.reset_wind();
   r.run(200.0f, 5.5f);
   NEAR(r.guard.wind(), 1100.0f);
   r.run(400.0f, -5.5f);
   NEAR(r.guard.wind(), -1100.0f);
   CHECK(r.guard.fault() == RotatorFault::NONE);
}

static void test_misses_lose_no_travel() {
   Shaft r;
   r.run(3.0f);
   r.guard.reset_wind();
   for (int i = 0; i < 300; i++) { r.answer = i % 10 > 1; r.tick(5.5f); }  // two in ten fail
   r.answer = true;
   r.run(1.0f);
   NEAR(r.guard.wind(), 165.0f);
   CHECK(r.guard.sensor_ok());
   CHECK(r.guard.fault() == RotatorFault::NONE);
}

static void test_stuck_or_silent_faults() {
   Shaft r;
   r.run(3.0f);
   r.guard.reset_wind();
   r.run(5.0f, 5.5f);
   r.stuck = true;
   r.run(9.0f, 5.5f);
   CHECK(r.guard.fault() == RotatorFault::AZ_STALL);

   Shaft q;
   q.run(3.0f);
   q.answer = false;
   q.run(1.0f);
   CHECK(!q.guard.sensor_ok());
   q.run(6.0f);
   CHECK(q.guard.fault() == RotatorFault::AZ_SENSOR);
   CHECK(!q.guard.wind_verified());
}

// A wind count saved with one azimuth source means nothing to another
static void test_saved_wind_belongs_to_its_source() {
   RotatorConfig mag, enc;
   enc.azKey = 1234;
   RotatorGuard g(mag);
   RotatorSample s;
   s.valid = true;
   s.az = 50.0f;
   for (int i = 0; i < 30; i++) g.sense(0.1f, s);
   g.reset_wind();
   RotatorSaved saved = g.snapshot();
   CHECK(sizeof(RotatorSaved) == 20);   // Unchanged, so the count saved by older firmware still loads
   CHECK(saved.azKey == 0);

   RotatorGuard same(mag);
   same.restore(saved);
   CHECK(same.wind_verified());

   RotatorGuard other(enc);
   other.restore(saved);
   CHECK(!other.wind_verified());
   CHECK(other.snapshot().azKey == 1234);

   // A fault survives the change
   saved.fault = (uint8_t) RotatorFault::AZ_STALL;
   RotatorGuard faulted(enc);
   faulted.restore(saved);
   CHECK(faulted.fault() == RotatorFault::AZ_STALL);
}

int main() {
   test_angle();
   test_offset_and_reverse();
   test_magnet();
   test_short_misses();
   test_key();
   test_counts_turns();
   test_misses_lose_no_travel();
   test_stuck_or_silent_faults();
   test_saved_wind_belongs_to_its_source();
   printf("as5600: %s\n", failures ? "FAILED" : "all passed");
   return failures ? 1 : 0;
}
