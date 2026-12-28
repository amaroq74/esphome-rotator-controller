#pragma once

// The settings written to an LSM303D, and a check of what it reads back.
// Plain C++, tested on a PC.

#include <cstdint>
#include <cstdio>
#include <string>

static const uint8_t LSM303D_WHO_AM_I = 0x0F;
static const uint8_t LSM303D_ID = 0x49;
static const uint8_t LSM303D_CTRL0 = 0x1F;

// CTRL0 to CTRL7. CTRL0, CTRL3 and CTRL4 are left at their defaults.
static const uint8_t LSM303D_SETTINGS[8] = {
   0b00000000,
   0b01010111,   // CTRL1: Acc output data rate = 50Hz all Acc axes enabled.
   0b00000000,   // CTRL2: Acc full scale = +/- 2g
   0b00000000,
   0b00000000,
   0b01100100,   // CTRL5: Mag output data rate = 6.25Hz Mag resolution = high
   0b00000000,   // CTRL6: Mag full scale = +/- 2gauss
   0b00000000,   // CTRL7: Mag low power mode = Off. Mag sensor mode = Continuous-conversion
};

// "OK", or every register that differs, such as "CTRL7 02 not 00" (hex)
inline std::string lsm303d_check(uint8_t id, const uint8_t *ctrl) {
   std::string out;
   char buf[32];

   if (id != LSM303D_ID) {
      snprintf(buf, sizeof(buf), "ID %02X not %02X", id, LSM303D_ID);
      out = buf;
   }
   for (int i = 0; i < 8; i++) {
      if (ctrl[i] == LSM303D_SETTINGS[i]) continue;
      snprintf(buf, sizeof(buf), "CTRL%d %02X not %02X", i, ctrl[i], LSM303D_SETTINGS[i]);
      if (!out.empty()) out += ", ";
      out += buf;
   }
   return out.empty() ? "OK" : out;
}
