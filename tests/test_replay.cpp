// Replays recorded history through the guard. Run with tests/run.sh.
//
// The recordings hold what the unprotected controller saw and did, once a
// second. The field strength was not recorded, so it plays no part here.
//
//   test_replay               check tests/data
//   test_replay FILE...       list the faults found in other recordings
#include "../components/rotator_controller/rotator_core.h"

#include <cstdio>
#include <vector>

using namespace esphome::rotator_controller;

struct Trip { double t; RotatorFault fault; bool driven; };

static std::vector<Trip> replay(const char *path) {
   std::vector<Trip> trips;
   FILE *f = fopen(path, "r");
   if (!f) { printf("cannot open %s\n", path); trips.push_back({0, RotatorFault::NONE, true}); return trips; }

   RotatorConfig cfg;
   RotatorGuard guard(cfg);
   char line[200];
   double t, last = -1e9;
   float az, el, va, ve;
   double driven = -1e9;
   if (!fgets(line, sizeof line, f)) line[0] = 0;
   while (fgets(line, sizeof line, f)) {
      if (sscanf(line, "%lf,%f,%f,%f,%f", &t, &az, &el, &va, &ve) != 5) continue;
      float dt = (float) (t - last);
      if (dt < 0.05f) continue;
      if (dt > 3.0f) { guard.reanchor(); dt = 1.0f; }
      last = t;
      if (va != 0.0f || ve != 0.0f) driven = t;
      RotatorSample s;
      s.valid = true; s.az = az; s.el = el;
      guard.sense(dt, s);
      guard.track(dt, va, ve);
      if (guard.fault() != RotatorFault::NONE) {
         trips.push_back({t, guard.fault(), t - driven < 6.0});
         guard.reset_fault();
      }
   }
   fclose(f);
   return trips;
}

int main(int argc, char **argv) {
   if (argc > 1) {
      for (int i = 1; i < argc; i++)
         for (auto &x : replay(argv[i])) printf("%s %.0f %s %s\n", argv[i], x.t, fault_to_string(x.fault), x.driven ? "driven" : "idle");
      return 0;
   }

   struct { const char *file; double after, before; } cases[] = {
      {"data/cable_wrap_1.csv", 330, 400},   // Reading fails at about 360 s
      {"data/cable_wrap_2.csv", 815, 835},   // Reading fails at 820 s
      {"data/gusts.csv", 0, 0},              // Antenna shoved back twice: no fault
      {"data/normal_passes.csv", 0, 0},
   };
   int bad = 0;
   for (auto &c : cases) {
      auto trips = replay(c.file);
      bool ok = c.before == 0 ? trips.empty() : !trips.empty() && trips[0].t >= c.after && trips[0].t <= c.before;
      if (trips.empty()) printf("%s  %s: no fault\n", ok ? "ok  " : "FAIL", c.file);
      else printf("%s  %s: %s at %.0f s\n", ok ? "ok  " : "FAIL", c.file, fault_to_string(trips[0].fault), trips[0].t);
      bad += !ok;
   }
   return bad;
}
