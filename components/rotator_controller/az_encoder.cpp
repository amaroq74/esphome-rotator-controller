// az_encoder.cpp - AS5600 magnetic encoder on the azimuth shaft.
// SPDX-License-Identifier: GPL-3.0-or-later

#include "az_encoder.h"
#include "esphome/core/log.h"

#include <cmath>

namespace esphome {
namespace rotator_controller {

// The chip's power-on settings are used, so nothing is written to it
static const uint8_t AS5600_STATUS = 0x0B;
static const uint8_t AS5600_RAW_ANGLE = 0x0C;
static const uint8_t AS5600_AGC = 0x1A;

void AzEncoder::read() {
   uint8_t status = 0;
   uint8_t raw[2] = {0, 0};
   bool ok = this->read_register(AS5600_STATUS, &status, 1) == i2c::ERROR_OK &&
             this->read_register(AS5600_RAW_ANGLE, raw, 2) == i2c::ERROR_OK;
   this->angle_.feed(ok, status, (uint16_t) ((raw[0] << 8) | raw[1]));
}

void AzEncoder::publish(float magAz) {
   uint8_t gain = 0;
   bool ok = this->read_register(AS5600_AGC, &gain, 1) == i2c::ERROR_OK;
   this->angleSensor_->publish_state(this->valid() ? this->angle_.angle() : NAN);
   this->gainSensor_->publish_state(ok ? gain : NAN);
   this->errorSensor_->publish_state(this->angle_.errors());
   this->magAzSensor_->publish_state(magAz);
   this->statusSensor_->publish_state(this->angle_.status());
}

void AzEncoder::dump_config(const char *TAG) {
   ESP_LOGCONFIG(TAG, "   Azimuth encoder: AS5600 at 0x%02X, %s", this->address_, this->angle_.status().c_str());
   LOG_SENSOR("   ", "Encoder Angle", this->angleSensor_);
   LOG_SENSOR("   ", "Encoder Gain", this->gainSensor_);
   LOG_SENSOR("   ", "Encoder Error Count", this->errorSensor_);
   LOG_SENSOR("   ", "Mag AZ", this->magAzSensor_);
   LOG_TEXT_SENSOR("   ", "Encoder Status", this->statusSensor_);
}

}  // namespace rotator_controller
}  // namespace esphome
