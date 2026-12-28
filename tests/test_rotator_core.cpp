// Tests for rotator_core. Run with tests/run.sh.
#include "../components/rotator_controller/rotator_core.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

using namespace esphome::rotator_controller;

static int failures = 0;
static bool failed;
#define CHECK(c) do { if (!(c)) { failed = true; printf("    %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, tol) do { float a_ = (a), b_ = (b); if (!(std::fabs(a_ - b_) <= (tol))) { failed = true; \
   printf("    %s:%d: %s = %.2f, expected %.2f\n", __FILE__, __LINE__, #a, a_, b_); } } while (0)

static float wrap(float d) { d = std::fmod(d + 180.0f, 360.0f); return d < 0 ? d + 180.0f : d - 180.0f; }

// The settings in rotor-control.yaml
static RotatorConfig station() {
   RotatorConfig c;
   c.errorMin = 3.0f; c.errorMax = 45.0f; c.errorGain = 0.10f; c.minSpeed = 0.6f; c.windMax = 720.0f;
   return c;
}

// A simulated rotator with the recorded speeds. turn is the true cable wind.
struct Rig {
   RotatorCore core{station()};
   float turn, el;
   float dt = 0.1f, t = 0.0f;
   bool azJam = false, elJam = false, badMag = false, weakField = true;
   float azSign = 1.0f;
   float cableStop = 1e9f;       // The cable stops the antenna at this wind
   std::function<float()> reading;  // Overrides the azimuth reading
   RotatorDrive out;

   explicit Rig(float az = 0.0f, float e = 2.0f, bool ready = true) : turn(az), el(e) {
      if (!ready) return;
      run(4.0f);
      core.request(RotatorState::RESET_WIND);
      run(0.2f);
   }
   void tick() {
      float va = std::fabs(out.az) > 0.9f ? 5.5f : std::fabs(out.az) > 0 ? 1.5f : 0.0f;
      float ve = std::fabs(out.el) > 0.9f ? 4.5f : std::fabs(out.el) > 0 ? 0.4f : 0.0f;
      if (!azJam) turn += azSign * std::copysign(va, out.az) * dt;
      if (turn < -cableStop) turn = -cableStop;
      if (turn > cableStop) turn = cableStop;
      if (!elJam) el += std::copysign(ve, out.el) * dt;
      RotatorSample s;
      s.valid = true;
      s.az = badMag ? -36.0f : wrap(turn);
      if (reading) s.az = reading();
      s.field = badMag && weakField ? 0.3f : 1.0f;
      s.el = el;
      out = core.step(dt, s);
      t += dt;
   }
   void run(float secs) { for (int n = (int) std::lround(secs / dt); n > 0; n--) tick(); }
   void track(float az, float e) { core.set_net(az, e); core.set_net_state(true); core.request(RotatorState::NETWORK); }
   bool moving() const { return out.az != 0.0f || out.el != 0.0f; }
   RotatorFault fault() const { return core.guard().fault(); }
};

struct Test { const char *name; std::function<void()> fn; };
static std::vector<Test> tests;
struct Add { Add(const char *n, std::function<void()> f) { tests.push_back({n, f}); } };
#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
#define TEST(name) static void CAT(t_, __LINE__)(); static Add CAT(a_, __LINE__)(name, CAT(t_, __LINE__)); static void CAT(t_, __LINE__)()

// ---- Normal operation

TEST("tracks to a commanded position and stops") {
   Rig r(10.0f);
   r.track(170.0f, 40.0f);
   r.run(60.0f);
   NEAR(wrap(r.turn), 170.0f, 3.1f);
   NEAR(r.el, 40.0f, 3.1f);
   CHECK(!r.moving());
   CHECK(r.fault() == RotatorFault::NONE);
}

TEST("wind counts whole turns") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CW);
   r.run(150.0f);
   CHECK(r.turn > 720.0f);
   NEAR(r.core.guard().wind(), r.turn, 1.0f);
}

TEST("unwinds past wind_max the right way, then tracks again") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CW);
   r.run(135.0f);
   CHECK(r.turn > 720.0f);
   r.track(0.0f, 0.0f);
   r.run(3.0f);
   CHECK(r.core.state() == RotatorState::UNWIND);
   CHECK(r.out.az < 0.0f);
   r.run(180.0f);
   CHECK(r.core.state() == RotatorState::NETWORK);
   NEAR(r.turn, 0.0f, 5.0f);
   CHECK(r.fault() == RotatorFault::NONE);
}

TEST("park unwinds, raises to 45 and stops") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CCW);
   r.run(80.0f);
   r.core.request(RotatorState::PARK);
   r.run(120.0f);
   NEAR(r.turn, 0.0f, 5.0f);
   NEAR(r.el, 45.0f, 3.1f);
   CHECK(r.core.state() == RotatorState::STOPPED);
   CHECK(r.fault() == RotatorFault::NONE);
}

TEST("losing the network client stops tracking") {
   Rig r(0.0f);
   r.track(170.0f, 0.0f);
   r.run(1.0f);
   CHECK(r.moving());
   r.core.set_net_state(false);
   r.run(0.2f);
   CHECK(!r.moving());
   CHECK(r.core.state() == RotatorState::STOPPED);
}

// ---- The incident of 2026-12-27

TEST("incident: magnetometer dies during a slew, antenna does not wrap") {
   for (bool weak : {true, false}) {  // with and without the field strength clue
      Rig r(15.6f);
      r.cableStop = 1235.0f;
      r.weakField = weak;
      r.track(177.39f, 0.0f);
      r.run(20.0f);
      float at = r.turn;
      CHECK(at > 100.0f);
      r.badMag = true;
      r.run(0.3f);
      CHECK(!r.moving());
      r.run(600.0f);
      CHECK(r.fault() == RotatorFault::AZ_SENSOR);
      CHECK(!r.moving());
      NEAR(r.turn, at, 3.0f);
      NEAR(r.core.guard().wind(), at, 3.0f);
   }
}

TEST("incident: driving into a wrapped cable stalls out within 9 s") {
   Rig r(0.0f);
   r.cableStop = 100.0f;
   r.core.request(RotatorState::ROTATE_CCW);
   while (r.turn > -100.0f && r.t < 60.0f) r.tick();
   r.run(9.0f);
   CHECK(r.fault() == RotatorFault::AZ_STALL);
   CHECK(!r.moving());
}

// ---- Sensor validity

TEST("a short dropout pauses the motors, then tracking resumes with the right wind") {
   Rig r(0.0f);
   r.track(170.0f, 0.0f);
   r.run(10.0f);
   r.badMag = true;
   r.run(2.0f);
   CHECK(!r.moving());
   r.badMag = false;
   r.run(1.0f);
   CHECK(r.moving());
   r.run(60.0f);
   NEAR(wrap(r.turn), 170.0f, 3.1f);
   NEAR(r.core.guard().wind(), r.turn, 1.0f);
   CHECK(r.fault() == RotatorFault::NONE);
}

TEST("a low field alone stops the motors, with no azimuth jump") {
   Rig r(0.0f);
   r.track(170.0f, 0.0f);
   r.run(5.0f);
   r.reading = [&r] { return wrap(r.turn); };
   r.badMag = true;
   r.run(0.3f);
   CHECK(!r.moving());
}

TEST("one bad field sample does not interrupt a slew") {
   Rig r(0.0f);
   r.track(170.0f, 0.0f);
   r.run(5.0f);
   r.reading = [&r] { return wrap(r.turn); };
   r.badMag = true;
   r.tick();
   r.badMag = false;
   r.tick();
   CHECK(r.moving());
}

TEST("a sensor that stops answering stops the motors and faults") {
   Rig r(0.0f);
   r.track(170.0f, 0.0f);
   r.run(5.0f);
   RotatorSample s;
   for (int i = 0; i < 60; i++) r.out = r.core.step(0.1f, s);
   CHECK(!r.moving());
   CHECK(r.fault() == RotatorFault::AZ_SENSOR);
}

TEST("a not-a-number reading is not trusted") {
   Rig r(0.0f);
   r.track(170.0f, 0.0f);
   r.run(5.0f);
   r.reading = [] { return NAN; };
   r.run(0.3f);
   CHECK(!r.moving());
   CHECK(std::isfinite(r.core.guard().wind()));
   CHECK(std::isfinite(r.core.guard().az()));
}

TEST("a gust shoving the antenna 45 degrees back is ridden out") {
   Rig r(17.0f);
   r.track(13.0f, 0.0f);
   float push = 0.0f;
   r.reading = [&r, &push] { return wrap(r.turn + push); };
   for (int i = 0; i < 30; i++) { push += 1.5f; r.tick(); }
   r.run(40.0f);
   CHECK(r.fault() == RotatorFault::NONE);
   NEAR(wrap(r.turn + push), 13.0f, 3.2f);
}

TEST("uneven tick timing does not look like a jump") {
   Rig r(0.0f);
   r.track(170.0f, 0.0f);
   r.run(3.0f);
   int paused = 0;
   for (int i = 0; i < 100; i++) {
      float az = r.turn;
      r.dt = i % 2 ? 0.005f : 0.195f;    // A late tick, then one right behind it
      r.reading = [az, &r, i] { return wrap(i % 2 ? az + 0.5f : r.turn); };
      r.tick();
      paused += !r.moving();
   }
   CHECK(paused == 0);
}

// ---- Stall

TEST("azimuth stall trips after 8 s at full drive, not before") {
   Rig r(0.0f);
   r.azJam = true;
   r.core.request(RotatorState::ROTATE_CW);
   r.run(7.5f);
   CHECK(r.fault() == RotatorFault::NONE);
   r.run(1.0f);
   CHECK(r.fault() == RotatorFault::AZ_STALL);
}

TEST("azimuth stall trips after 16 s at low drive, not before") {
   Rig r(0.0f);
   r.azJam = true;
   r.track(5.0f, 2.0f);
   r.run(15.0f);
   CHECK(r.fault() == RotatorFault::NONE);
   r.run(2.0f);
   CHECK(r.fault() == RotatorFault::AZ_STALL);
}

TEST("sensor noise does not hide a stall") {
   Rig r(0.0f);
   r.azJam = true;
   int n = 0;
   r.reading = [&n] { return (n++ % 7) * 0.2f - 0.6f; };
   r.core.request(RotatorState::ROTATE_CW);
   r.run(9.0f);
   CHECK(r.fault() == RotatorFault::AZ_STALL);
}

TEST("elevation stall trips on its own") {
   Rig r(0.0f);
   r.elJam = true;
   r.core.request(RotatorState::RAISE);
   r.run(4.5f);
   CHECK(r.fault() == RotatorFault::NONE);
   r.run(1.0f);
   CHECK(r.fault() == RotatorFault::EL_STALL);
   CHECK(!r.moving());
   CHECK(r.core.guard().wind_verified());
}

TEST("turning the wrong way trips") {
   Rig r(0.0f);
   r.azSign = -1.0f;
   r.core.request(RotatorState::ROTATE_CW);
   r.run(20.0f);
   CHECK(r.fault() == RotatorFault::AZ_WRONG_WAY || r.fault() == RotatorFault::AZ_STALL);
   CHECK(std::fabs(r.turn) < 60.0f);
}

TEST("a wandering reading with the drive flipping direction trips the drive budget") {
   RotatorConfig c = station();
   RotatorGuard g(c);
   RotatorSample s; s.valid = true;
   for (int i = 0; i < 40; i++) g.sense(0.1f, s);
   for (int i = 0; i < 1200 && g.fault() == RotatorFault::NONE; i++) {
      s.az = 10.0f * std::sin(i * 0.05f);
      g.sense(0.1f, s);
      g.track(0.1f, (i / 50) % 2 ? 1.0f : -1.0f, 0.0f);
   }
   CHECK(g.fault() == RotatorFault::AZ_WRONG_WAY);
}

TEST("short dropouts do not hide a jammed antenna") {
   Rig r(0.0f);
   r.azJam = true;
   r.core.request(RotatorState::ROTATE_CW);
   int n = 0;
   r.reading = [&n] { return n++ % 60 == 59 ? 6.0f : 0.0f; };   // A one tick blip every 6 s
   r.run(30.0f);
   CHECK(r.fault() == RotatorFault::AZ_STALL);
}

TEST("short dropouts do not hide a stuck reading while tracking") {
   Rig r(27.0f);
   r.track(170.0f, 0.0f);
   int n = 0;
   r.reading = [&n] { return n++ % 40 == 39 ? 33.0f : 27.0f; };
   r.run(60.0f);
   CHECK(r.fault() == RotatorFault::AZ_STALL);
   CHECK(r.turn < 100.0f);
}

// ---- Unwind

TEST("unwind that makes the wind worse trips") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CW);
   r.run(40.0f);
   r.azSign = -1.0f;   // now turns against the command
   float w = r.turn;
   r.core.request(RotatorState::UNWIND);
   r.run(60.0f);
   CHECK(r.fault() != RotatorFault::NONE);
   CHECK(r.turn < w + 60.0f);
}

TEST("unwind that never finishes trips on time") {
   RotatorConfig c = station();
   c.azBudget = 1e9f;   // Leave only the time limit
   RotatorCore core(c);
   RotatorSample s; s.valid = true; s.az = 100.0f; s.el = 45.0f;
   for (int i = 0; i < 40; i++) core.step(0.1f, s);
   CHECK(core.request(RotatorState::RESET_WIND));
   CHECK(core.request(RotatorState::PARK));
   for (int i = 0; i < 690; i++) { s.az -= 0.05f; core.step(0.1f, s); }   // Limit is (100 + 180) / 4 = 70 s
   CHECK(core.guard().fault() == RotatorFault::NONE);
   for (int i = 0; i < 30; i++) { s.az -= 0.05f; core.step(0.1f, s); }
   CHECK(core.guard().fault() == RotatorFault::UNWIND_LIMIT);
}

TEST("a wrong wind count does not block jogging the cable straight") {
   Rig r(0.0f);
   RotatorSaved s = r.core.guard().snapshot();
   s.wind = 925.0f; s.windVerified = 0;
   Rig b(wrap(925.0f), 2.0f, false);
   b.core.guard().restore(s);
   b.run(4.0f);
   CHECK(b.core.request(RotatorState::ROTATE_CW));
   b.run(2.0f);
   CHECK(b.out.az > 0.0f);
}

TEST("jogging stops 180 degrees past wind_max") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CW);
   r.run(300.0f);
   CHECK(!r.moving());
   NEAR(r.turn, 900.0f, 3.0f);
}

TEST("a long dropout while another fault is latched still unverifies the wind") {
   Rig r(0.0f);
   r.elJam = true;
   r.core.request(RotatorState::RAISE);
   r.run(6.0f);
   CHECK(r.fault() == RotatorFault::EL_STALL);
   r.badMag = true;
   r.run(8.0f);
   r.badMag = false;
   r.run(4.0f);
   CHECK(r.fault() == RotatorFault::EL_STALL);
   CHECK(!r.core.guard().wind_verified());
}

TEST("a momentary wind reading over the limit does not start an unwind") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CW);
   while (r.core.guard().wind() < 721.0f && r.t < 200.0f) r.tick();
   r.track(wrap(r.turn - 10.0f), 0.0f);
   r.run(1.0f);
   CHECK(r.core.state() == RotatorState::NETWORK);
}

// ---- Latched fault

static Rig stalled() {
   Rig r(0.0f);
   r.azJam = true;
   r.core.request(RotatorState::ROTATE_CW);
   r.run(9.0f);
   r.azJam = false;
   return r;
}

TEST("nothing but reset_fault clears a fault") {
   Rig r = stalled();
   for (auto m : {RotatorState::NETWORK, RotatorState::STOPPED, RotatorState::ROTATE_CCW, RotatorState::RESET_WIND, RotatorState::PARK}) {
      CHECK(!r.core.request(m));
      r.run(1.0f);
      CHECK(r.core.state() == RotatorState::FAULT);
      CHECK(!r.moving());
   }
   r.track(90.0f, 0.0f);
   r.run(1.0f);
   CHECK(!r.moving());
   CHECK(!r.core.can_track());
   r.core.reset_fault();
   r.run(0.2f);
   CHECK(r.core.state() == RotatorState::STOPPED);
   CHECK(!r.moving());
}

TEST("after an azimuth fault only jogging works until the wind is reset") {
   Rig r = stalled();
   r.core.reset_fault();
   for (auto m : {RotatorState::NETWORK, RotatorState::MANUAL, RotatorState::PARK, RotatorState::UNWIND}) CHECK(!r.core.request(m));
   CHECK(!r.core.can_track());
   CHECK(r.core.request(RotatorState::ROTATE_CCW));
   r.run(3.0f);
   CHECK(r.out.az < 0.0f);
   CHECK(r.core.request(RotatorState::STOPPED));
   CHECK(r.core.request(RotatorState::RESET_WIND));
   r.run(0.2f);
   CHECK(r.core.can_track());
   CHECK(r.core.request(RotatorState::NETWORK));
}

TEST("jogging with a dead magnetometer works after reset, for 70 s a press") {
   Rig r(0.0f);
   r.badMag = true;
   r.run(6.0f);
   CHECK(r.fault() == RotatorFault::AZ_SENSOR);
   r.core.reset_fault();
   r.run(30.0f);
   CHECK(r.fault() == RotatorFault::NONE);
   CHECK(!r.core.request(RotatorState::RESET_WIND) || !r.core.can_track());
   CHECK(r.core.request(RotatorState::ROTATE_CW));
   r.run(69.0f);
   CHECK(r.out.az > 0.0f);
   r.run(2.0f);
   CHECK(!r.moving());
   CHECK(r.core.state() == RotatorState::STOPPED);
   CHECK(r.fault() == RotatorFault::NONE);
   CHECK(r.core.request(RotatorState::ROTATE_CW));
   r.run(1.0f);
   CHECK(r.moving());
}

TEST("a jog with the wind unverified stops after 70 s even with a good sensor") {
   Rig r(30.0f, 2.0f, false);
   r.run(4.0f);
   CHECK(r.core.request(RotatorState::ROTATE_CW));
   r.run(69.0f);
   CHECK(r.moving());
   r.run(2.0f);
   CHECK(!r.moving());
   CHECK(r.core.state() == RotatorState::STOPPED);
}

TEST("a commanded position that is not a number is ignored") {
   Rig r(0.0f);
   r.track(NAN, NAN);
   r.run(1.0f);
   CHECK(std::isfinite(r.out.az) && std::isfinite(r.out.el));
   CHECK(std::isfinite(r.core.req_az()));
   r.core.set_req(NAN, NAN);
   CHECK(std::isfinite(r.core.req_az()));
}

TEST("a fault and the wind survive a restart") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CW);
   r.run(100.0f);
   r.azJam = true;
   r.run(9.0f);
   CHECK(r.fault() == RotatorFault::AZ_STALL);
   Rig b(r.turn + 20.0f, 2.0f, false);   // Antenna moved a little while off
   b.core.guard().restore(r.core.guard().snapshot());
   b.run(4.0f);
   CHECK(b.fault() == RotatorFault::AZ_STALL);
   CHECK(b.core.state() == RotatorState::FAULT);
   CHECK(!b.core.guard().wind_verified());
   NEAR(b.core.guard().wind(), b.turn, 1.0f);
}

TEST("wind is unverified on the first boot") {
   Rig r(30.0f, 2.0f, false);
   r.run(4.0f);
   CHECK(!r.core.guard().wind_verified());
   CHECK(!r.core.request(RotatorState::NETWORK));
   CHECK(r.core.request(RotatorState::RESET_WIND));
   r.run(0.2f);
   CHECK(r.core.request(RotatorState::NETWORK));
}

TEST("saved data from another version is ignored") {
   Rig r(0.0f, 2.0f, false);
   RotatorSaved s = r.core.guard().snapshot();
   s.version = 77; s.wind = 500.0f; s.windVerified = 1; s.fault = 2;
   r.core.guard().restore(s);
   r.run(4.0f);
   CHECK(!r.core.guard().wind_verified());
   NEAR(r.core.guard().wind(), 0.0f, 1.0f);
   CHECK(r.fault() == RotatorFault::NONE);
}

TEST("calibration stops the motors and unverifies the wind") {
   Rig r(0.0f);
   r.core.request(RotatorState::ROTATE_CW);
   r.run(2.0f);
   r.core.suspend();
   CHECK(r.core.state() == RotatorState::STOPPED);
   CHECK(!r.core.guard().wind_verified());
}

int main() {
   for (auto &t : tests) {
      failed = false;
      t.fn();
      printf("%s  %s\n", failed ? "FAIL" : "ok  ", t.name);
      failures += failed;
   }
   printf("%d of %d failed\n", failures, (int) tests.size());
   return failures != 0;
}
