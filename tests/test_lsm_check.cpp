// Tests for the sensor settings check. Runs on a PC: tests/run.sh
#include "../components/rotator_controller/lsm_check.h"

#include <cstdio>

static int failed = 0;

static void check(const char *name, const std::string &got, const std::string &want) {
   bool ok = got == want;
   printf("%s  %s\n", ok ? "ok  " : "FAIL", name);
   if (!ok) printf("    got \"%s\", want \"%s\"\n", got.c_str(), want.c_str());
   failed += !ok;
}

int main() {
   const uint8_t good[8]  = {0x00, 0x57, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00};
   const uint8_t reset[8] = {0x00, 0x07, 0x00, 0x00, 0x00, 0x18, 0x20, 0x02};   // Power on defaults
   const uint8_t off[8]   = {0x00, 0x57, 0x00, 0x00, 0x00, 0x64, 0x00, 0x02};

   check("settings as written are OK", lsm303d_check(0x49, good), "OK");
   check("a magnetometer switched off is named", lsm303d_check(0x49, off), "CTRL7 02 not 00");
   check("a chip that lost its settings lists them all", lsm303d_check(0x49, reset),
         "CTRL1 07 not 57, CTRL5 18 not 64, CTRL6 20 not 00, CTRL7 02 not 00");
   check("a wrong chip id is named", lsm303d_check(0xFF, good), "ID FF not 49");

   printf("%d failed\n", failed);
   return failed != 0;
}
