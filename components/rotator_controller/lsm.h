//lsm.h - Library for LSM303 Accelerometer/Magnetometer.
//Copyright (c) 2015-2018 Julie VK3FOWL and Joe VK3YSP
//Released under the GNU General Public License.
//For more information please visit http://www.sarcnet.org
//Submitted for publication in Amateur Radio magazine: December 2015
//First published in Amateur Radio magazine: May 2016
//Upgraded MkII version published in Amateur Radio magazine: October 2016
//Reference: ST Datasheet: LSM303 Ultra-compact high-performance eCompass module: 3D accelerometer and 3D magnetometer
//There are two types of supported sensor boards containing the LSM303D or LSL303DHLC integrated circuits.
//Because the flat side of the sensor board is attached on the top of the antenna boom, with the long side of the sensor board parallel to the boom,
//the sensor axes (X', Y' and Z') are not the same as the reference axes (X, Y and Z) used in the software and our original article.
//X = -Y', Y = X' and Z = Z'. Also, the gravity field vector G is the opposite of the device acceleration vector A.
//Therefore the following transformations apply: MX = -MY', MY = MX', MZ = MZ', GX = AY', GY = -AX', GZ = -AZ'.
//Release 5
//Supports LSM303D or LSM303DLHC 3D Accelerometer/Magnetometer
//
// RTH
// Code cleanup
// Removed support for LM303D - Now restored
// Added data valid signal

#ifndef LSM_H
#define LSM_H

#include <Arduino.h>
#include "cal.h"
#include "fil.h"
#include "vec.h"
#include "lsm_check.h"
#include "esphome/components/i2c/i2c.h"

//LSM303D Registers
// 0x1D (SDO/SA0 high) = 0b0011101, 0x1E (SDO/SA0 low) = 0b0011110
#define LSM303D_ADDRESS_0 0x1D
#define LSM303D_ADDRESS_1 0x1E
#define LSM303D_OUT_X_L_A 0x28
#define LSM303D_OUT_X_L_M 0x08
#define LSM303D_CTRL1 0x20
#define LSM303D_CTRL2 0x21
#define LSM303D_CTRL3 0x22
#define LSM303D_CTRL4 0x23
#define LSM303D_CTRL5 0x24
#define LSM303D_CTRL6 0x25
#define LSM303D_CTRL7 0x26

//LSM303DLHC Registers
#define LSM303DLHC_ADDRESS_A 0b0011001
#define LSM303DLHC_ADDRESS_M 0b0011110
#define LSM303DLHC_OUT_X_L_A 0x28
#define LSM303DLHC_OUT_X_H_M 0x03
#define LSM303DLHC_CTRL_REG1_A 0x20
#define LSM303DLHC_CTRL_REG4_A 0x23
#define LSM303DLHC_CRA_REG_M 0x00
#define LSM303DLHC_CRB_REG_M 0x01
#define LSM303DLHC_MR_REG_M 0x02

#define VALID_TIMEOUT 1000
#define RESET_WAIT 1000

class Lsm {
   public:

      Lsm(float alpha, float calMd, Vec calMe, Vec calMs, Vec calGe, Vec calGs, esphome::i2c::I2CDevice *i2c, bool use303D, uint8_t lsm303d_addr = LSM303D_ADDRESS_1);

      void update();
      void calibrate();
      void calReset();
      void reinit();      // Write the chip's settings again

      // Reads the chip's settings back: "OK", or what differs
      std::string checkSettings();

      float getAZ();
      float getEL();

      // From the latest unfiltered readings
      float getMX();
      float getMY();
      float getMZ();
      float getField();   // Calibrated field strength, about 1.0 when healthy
      float getDip();     // Angle of the field below the horizon, in degrees

      uint32_t getResetCount();
      uint32_t getValidCount();
      uint32_t getErrorCount();
      uint32_t getCalibCount();

      char * getCalString();

      uint64_t lastData;
      uint64_t lastWait;


   private:

      // I2c Device
      esphome::i2c::I2CDevice *i2c;
      uint8_t lsm303d_addr_;

      //Calibration data
      float cal_md;                        // The magnetic declination
      Vec cal_me, cal_ge, cal_ms, cal_gs;  // Calibration vectors

      const float rad2deg = 57.295779513;   //Degrees per radian

      float az, el;
      uint32_t resetCount;
      uint32_t validCount;
      uint32_t errorCount;
      uint32_t calibCount;
      bool _use303D;

      void readGM(bool filtEn = true);

      //Uncalibrated magnetometer and accelerometer values
      float mx, my, mz, gx, gy, gz;

      //The same before the low pass filter
      float rmx, rmy, rmz, rgx, rgy, rgz;

      Vec rawM();
      Vec rawG();

      bool reset();

      bool readG(bool filtEn);

      bool readM(bool filtEn);

      void writeReg(uint8_t address, uint8_t reg, uint8_t value);

      uint8_t readReg(uint8_t address, uint8_t reg);

      //Create calibration objects for each axis
      Cal calMX, calMY, calMZ, calGX, calGY, calGZ;

      //Create filter objects for each axis
      Fil filMX, filMY, filMZ, filGX, filGY, filGZ;

      // Calibration string
      char calString[1000];
};
#endif
