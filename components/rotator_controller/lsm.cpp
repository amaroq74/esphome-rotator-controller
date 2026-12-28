//lsm.cpp - Library for LSM303 Accelerometer/Magnetometer.
//Copyright (c) 2015-2018 Julie VK3FOWL and Joe VK3YSP
//Released under the GNU General Public License.
//For more information please visit http://www.sarcnet.org
//Submitted for publication in Amateur Radio magazine: December 2015
//First published in Amateur Radio magazine: May 2016
//Upgraded Mk2 version published in Amateur Radio magazine: October 2016
//Reference: ST Datasheet: LSM303 Ultra-compact high-performance eCompass module: 3D accelerometer and 3D magnetometer
//There are two types of supported sensor boards containing the LSM303D or LSL303DHLC integrated circuits.
//Because the flat side of the sensor board is attached on the top of the antenna boom, with the long side of the sensor board parallel to the boom,
//the sensor axes (X', Y' and Z') are not the same as the reference axes (X, Y and Z) used in the software and our original article.
//X = -Y', Y = X' and Z = Z'. Also, the gravity field vector G is the opposite of the device acceleration vector A.
//Therefore the following transformations apply: MX = -MY', MY = MX', MZ = MZ', GX = AY', GY = -AX', GZ = -AZ'.
//Supports LSM303D or LSM303DLHC 3D Accelerometer/Magnetometer

// RTH
// Code cleanup
// Removed support for LM303D - Now restored
// Added data valid signal and counters

#include "lsm.h"

//Public methods

Lsm::Lsm(float alpha, float calMd, Vec calMe, Vec calMs, Vec calGe, Vec calGs, esphome::i2c::I2CDevice *i2c, bool use303D, uint8_t lsm303d_addr):
   cal_md(calMd), cal_me(calMe), cal_ge(calGe), cal_ms(calMs), cal_gs(calGs),
   filMX(alpha), filMY(alpha), filMZ(alpha), filGX(alpha), filGY(alpha), filGZ(alpha), i2c(i2c) {

   //Constructor
   validCount = 0;
   resetCount = 0;
   errorCount = 0;
   calibCount = 0;
   az = 0;
   el = 0;
   mx = my = mz = gx = gy = gz = 0;
   rmx = rmy = rmz = rgx = rgy = rgz = 0;
   calString[0] = 0;
   lastData = 0;
   lastWait = 0;
   _use303D = use303D;
   lsm303d_addr_ = lsm303d_addr;
}

float Lsm::getAZ() { return az; }
float Lsm::getEL() { return el; }
float Lsm::getMX() { return rmx; }
float Lsm::getMY() { return rmy; }
float Lsm::getMZ() { return rmz; }

Vec Lsm::rawM() { return Vec((rmx - cal_me.i) / cal_ms.i, (rmy - cal_me.j) / cal_ms.j, (rmz - cal_me.k) / cal_ms.k); }
Vec Lsm::rawG() { return Vec((rgx - cal_ge.i) / cal_gs.i, (rgy - cal_ge.j) / cal_gs.j, (rgz - cal_ge.k) / cal_gs.k); }

float Lsm::getField() { return rawM().mod(); }

float Lsm::getDip() {
   // G points down
   float d = rawM().unit().dot(rawG().unit());
   return asin(constrain(d, -1.0f, 1.0f)) * rad2deg;
}

uint32_t Lsm::getResetCount() { return resetCount; }
uint32_t Lsm::getValidCount() { return validCount; }
uint32_t Lsm::getErrorCount() { return errorCount; }
uint32_t Lsm::getCalibCount() { return calibCount; }
char * Lsm::getCalString() { return calString; }

bool Lsm::reset() {

   // Start of wait
   if ( lastWait == 0 ) {
      lastWait = millis();
      return true;
   }

   if ( (millis() - lastWait) < RESET_WAIT ) return true;
   lastWait = 0;

   if ( _use303D ) {
      for (uint8_t reg : {LSM303D_CTRL1, LSM303D_CTRL2, LSM303D_CTRL5, LSM303D_CTRL6, LSM303D_CTRL7})
         writeReg(lsm303d_addr_, reg, LSM303D_SETTINGS[reg - LSM303D_CTRL0]);
   }
   else {
      writeReg(LSM303DLHC_ADDRESS_A, LSM303DLHC_CTRL_REG1_A, 0b01000111); //Acc output data rate = 50Hz all Acc axes enabled.
      writeReg(LSM303DLHC_ADDRESS_A, LSM303DLHC_CTRL_REG4_A, 0b00001000); //Acc full scale = +/- 2g, High Resolution Enable
      writeReg(LSM303DLHC_ADDRESS_M, LSM303DLHC_CRA_REG_M, 0b00011000); //Mag output data rate = 30Hz
      writeReg(LSM303DLHC_ADDRESS_M, LSM303DLHC_CRB_REG_M, 0b00101000); //Mag full scale = +/- 1.3g
      writeReg(LSM303DLHC_ADDRESS_M, LSM303DLHC_MR_REG_M, 0b00000000); //Mag Continuous Conversion Mode
   }

   ++resetCount;

   return false;
}

void Lsm::readGM(bool filtEn) {

   if ( validCount == 0 && reset() ) {}

   else if ( readG(filtEn) && readM(filtEn) ) {
      lastData = millis();
      ++validCount;
   }

   else {
      ++errorCount;
      if ( (millis() - lastData) > VALID_TIMEOUT ) validCount = 0;
   }
}

void Lsm::reinit() {
   validCount = 0;
   lastWait = 0;
}

std::string Lsm::checkSettings() {
   if ( !_use303D ) return "Not supported";
   if ( resetCount == 0 ) return "Waiting";

   uint8_t id, ctrl[8];

   i2c->set_i2c_address(lsm303d_addr_);
   if ( i2c->read_register(LSM303D_WHO_AM_I, &id, 1) != 0 ||
        i2c->read_register(LSM303D_CTRL0 | 0x80, ctrl, 8) != 0 ) return "No answer";

   return lsm303d_check(id, ctrl);
}

void Lsm::calReset() {
   calMX.reset();
   calMY.reset();
   calMZ.reset();
   calGX.reset();
   calGY.reset();
   calGZ.reset();
   calibCount = 0;
}

void Lsm::calibrate() {

   readGM(true);

   if ( validCount == 0 ) return;

   // Calculate the 3D scaling factors and errors for the magnetometer and accelerometer
   bool changed = false;

   //Update exisiting maximums and minimums based on current values
   changed = calMX.sample(mx, changed);
   changed = calMY.sample(my, changed);
   changed = calMZ.sample(mz, changed);
   changed = calGX.sample(gx, changed);
   changed = calGY.sample(gy, changed);
   changed = calGZ.sample(gz, changed);

   if (changed) {

      //Calculate the error vectors
      cal_me = Vec(calMX.offset, calMY.offset, calMZ.offset);
      cal_ge = Vec(calGX.offset, calGY.offset, calGZ.offset);

      //Caclulate the scaling vectors
      cal_ms = Vec(calMX.scale, calMY.scale, calMZ.scale);
      cal_gs = Vec(calGX.scale, calGY.scale, calGZ.scale);

      ++calibCount;
      sprintf(calString, "Calibration ME = (%f, %f, %f), MS = (%f, %f, %f), GE = (%f, %f, %f), GS = (%f, %f, %f)",
              cal_me.i, cal_me.j, cal_me.k, cal_ms.i, cal_ms.j, cal_ms.k,
              cal_ge.i, cal_ge.j, cal_ge.k, cal_gs.i, cal_gs.j, cal_gs.k);
   }
}

void Lsm::update() {

   // Get the antenna azimuth and elevation angles
   // Get the unit vectors for the earth's magnetic and gravitational fields
   // For each component subtract the error and divide by the scaling factor
   readGM();

   if ( validCount == 0 ) return;

   Vec M = Vec((mx - cal_me.i) / cal_ms.i, (my - cal_me.j) / cal_ms.j, (mz - cal_me.k) / cal_ms.k).unit();
   Vec G = Vec((gx - cal_ge.i) / cal_gs.i, (gy - cal_ge.j) / cal_gs.j, (gz - cal_ge.k) / cal_gs.k).unit();

   // Define the antenna axes as the main reference axes
   Vec X = Vec(1.0, 0.0, 0.0); // The antenna X vector
   Vec Y = Vec(0.0, 1.0, 0.0); // The antenna Y (boresight) vector
   Vec Z = Vec(0.0, 0.0, 1.0); // The antenna Z vector

   // Compute the magnetic ground axes relative to the antenna axes
   Vec E = G.cross(M);         // The magnetic East vector
   Vec N = E.cross(G);         // The magnetic North vector
   Vec U = G.neg();            // The magnetic Up vector

   // Compute the projections of the antenna axes onto the magnetic ground axes
   float Xn = X.dot(N);        // The scalar projection of X onto N
   float Xe = X.dot(E);        // The scalar projection of X onto E
   float Yu = Y.dot(U);        // The scalar projection of Y onto U
   float Zu = Z.dot(U);        // The scalar projection of Z onto U

   // Compute the true antenna pointing angles relative to the magnetic ground axes
   az = atan2(-Xn, Xe) * rad2deg + cal_md;  // The azimuth angle in degrees using the X-axis
   el = atan2(Yu, Zu) * rad2deg;            // The elevation angle in degrees using the Y-axis
   if (az >  180) az -= 360;               // Normalise to -180..180 after adding declination
   if (az < -180) az += 360;
}

//Private methods
bool Lsm::readG(bool filtEn) {
   bool ret;
   uint8_t rdata[6];
   esphome::i2c::ErrorCode ec;

   // Read the 3D accelerometer to determine the gravitational field vector
   if ( _use303D ) {
      i2c->set_i2c_address((uint8_t)lsm303d_addr_);
      ec = i2c->read_register(LSM303D_OUT_X_L_A | 0x80, rdata, 6);
   } else {
      i2c->set_i2c_address((uint8_t)LSM303DLHC_ADDRESS_A);
      ec = i2c->read_register(LSM303DLHC_OUT_X_L_A | 0x80, rdata, 6);
   }

   if ( ec == 0 ) {

      // Both chips: little-endian, X-Y-Z axis order
      // [XL, XH, YL, YH, ZL, ZH]
      int16_t rx = (int16_t)((rdata[1] << 8) | rdata[0]);
      int16_t ry = (int16_t)((rdata[3] << 8) | rdata[2]);
      int16_t rz = (int16_t)((rdata[5] << 8) | rdata[4]);

      // LSM303D chip is rotated 90° on the PCB relative to board markings; correct here.
      if ( _use303D ) { int16_t t = rx; rx = ry; ry = -t; }

      // Perform the axis transformation: GX = AY', GY = -AX', GZ = -AZ'
      rgx = float(ry);
      rgy = -1.0 * float(rx);
      rgz = -1.0 * float(rz);

      gx = filtEn ? filGX.lpf(rgx) : rgx;
      gy = filtEn ? filGY.lpf(rgy) : rgy;
      gz = filtEn ? filGZ.lpf(rgz) : rgz;

      ret = true;
   }
   else ret = false;

   return ret;
}

bool Lsm::readM(bool filtEn) {
   bool ret;
   uint8_t rdata[6];
   esphome::i2c::ErrorCode ec;

   // Read the 3D accelerometer to determine the gravitational field vector
   if ( _use303D ) {
      i2c->set_i2c_address((uint8_t)lsm303d_addr_);
      ec = i2c->read_register(LSM303D_OUT_X_L_M | 0x80, rdata, 6);
   } else {
      i2c->set_i2c_address((uint8_t)LSM303DLHC_ADDRESS_M);
      ec = i2c->read_register(LSM303DLHC_OUT_X_H_M | 0x80, rdata, 6);
   }

   if ( ec == 0 ) {

      int16_t rx, ry, rz;

      if ( _use303D ) {
         // LSM303D: little-endian, X-Y-Z axis order
         // [XL, XH, YL, YH, ZL, ZH]
         rx = (int16_t)((rdata[1] << 8) | rdata[0]);
         ry = (int16_t)((rdata[3] << 8) | rdata[2]);
         rz = (int16_t)((rdata[5] << 8) | rdata[4]);
         // LSM303D chip is rotated 90° on the PCB relative to board markings; correct here.
         int16_t t = rx; rx = ry; ry = -t;
      } else {
         // LSM303DLHC: big-endian, X-Z-Y axis order
         // [XH, XL, ZH, ZL, YH, YL]
         rx = (int16_t)((rdata[0] << 8) | rdata[1]);
         ry = (int16_t)((rdata[4] << 8) | rdata[5]);
         rz = (int16_t)((rdata[2] << 8) | rdata[3]);
      }

      // Perform the axis transformation: MX = -MY', MY = MX', MZ = MZ'
      rmx = -1.0 * float(ry);
      rmy = float(rx);
      rmz = float(rz);

      mx = filtEn ? filMX.lpf(rmx) : rmx;
      my = filtEn ? filMY.lpf(rmy) : rmy;
      mz = filtEn ? filMZ.lpf(rmz) : rmz;

      ret = true;
   }
   else ret = false;

   return ret;
}

void Lsm::writeReg(uint8_t address, uint8_t reg, uint8_t value) {
   uint8_t wdata[1];

   wdata[0] = value;

   i2c->set_i2c_address(address);
   i2c->write_register(reg, wdata, 1);
}

uint8_t Lsm::readReg(uint8_t address, uint8_t reg) {
   uint8_t rdata[1];

   i2c->set_i2c_address(address);
   i2c->read_register(reg, rdata, 1);

   return rdata[0];
}
