// az_encoder.h - AS5600 magnetic encoder on the azimuth shaft.
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "esphome/components/i2c/i2c.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

#include "as5600_angle.h"

namespace esphome {
namespace rotator_controller {

class AzEncoder : public i2c::I2CDevice {
   public:
      void set_offset(float offset) { this->angle_.set_offset(offset); }
      void set_reversed(bool reversed) { this->angle_.set_reversed(reversed); }
      void set_angle_sensor(sensor::Sensor *s) { this->angleSensor_ = s; }
      void set_gain_sensor(sensor::Sensor *s) { this->gainSensor_ = s; }
      void set_error_count_sensor(sensor::Sensor *s) { this->errorSensor_ = s; }
      void set_mag_az_sensor(sensor::Sensor *s) { this->magAzSensor_ = s; }
      void set_status_sensor(text_sensor::TextSensor *s) { this->statusSensor_ = s; }

      void read();
      void publish(float magAz);
      void dump_config(const char *tag);

      bool valid() const { return this->angle_.valid(); }
      float azimuth() const { return this->angle_.azimuth(); }
      uint16_t key() const { return this->angle_.key(); }

   protected:
      As5600Angle angle_;
      sensor::Sensor *angleSensor_{nullptr};
      sensor::Sensor *gainSensor_{nullptr};
      sensor::Sensor *errorSensor_{nullptr};
      sensor::Sensor *magAzSensor_{nullptr};
      text_sensor::TextSensor *statusSensor_{nullptr};
};

}  // namespace rotator_controller
}  // namespace esphome
