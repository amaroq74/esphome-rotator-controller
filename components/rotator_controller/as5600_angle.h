// as5600_angle.h - Turns AS5600 register readings into an antenna azimuth.
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Plain C++, tested on a PC (see tests/).
#pragma once

#include <cmath>
#include <cstdint>
#include <string>

namespace esphome {
namespace rotator_controller {

// STATUS register bits
static constexpr uint8_t AS5600_MH = 0x08;  // Magnet too strong
static constexpr uint8_t AS5600_ML = 0x10;  // Magnet too weak
static constexpr uint8_t AS5600_MD = 0x20;  // Magnet detected

class As5600Angle {
   public:
      void set_offset(float offset) { this->offset_ = offset; }
      void set_reversed(bool reversed) { this->reversed_ = reversed; }

      // One reading. ok is false if the chip did not answer.
      void feed(bool ok, uint8_t status, uint16_t raw) {
         this->answered_ = ok;
         this->status_ = ok ? status : 0;
         if (ok && (status & AS5600_MD)) {
            this->raw_ = raw & 0x0FFF;
            this->misses_ = 0;
            this->seen_ = true;
            return;
         }
         ++this->errors_;
         if (this->misses_ <= MAX_MISSES) ++this->misses_;
      }

      // The last angle is held through a couple of failed readings: at full
      // speed the antenna moves under 2 degrees in that time.
      bool valid() const { return this->seen_ && this->misses_ <= MAX_MISSES; }

      float angle() const { return this->raw_ * (360.0f / 4096.0f); }  // The chip's own, 0 to 360

      float azimuth() const {  // -180 to 180
         float az = std::fmod((this->reversed_ ? -this->angle() : this->angle()) + this->offset_, 360.0f);
         if (az > 180.0f) az -= 360.0f;
         if (az < -180.0f) az += 360.0f;
         return az;
      }

      uint32_t errors() const { return this->errors_; }

      std::string status() const {
         if (!this->answered_) return "No answer";
         if (!(this->status_ & AS5600_MD)) return "No magnet";
         if (this->status_ & AS5600_MH) return "Magnet strong";
         if (this->status_ & AS5600_ML) return "Magnet weak";
         return "OK";
      }

      // Identifies the azimuth scale, so a wind count saved with another one
      // is not trusted. Never 0, which stands for the magnetometer.
      uint16_t key() const {
         int32_t tenths = (int32_t) std::lround(this->offset_ * 10.0f) % 3600;
         if (tenths < 0) tenths += 3600;
         return (uint16_t) (1 + tenths + (this->reversed_ ? 3600 : 0));
      }

   protected:
      static constexpr int MAX_MISSES = 2;

      float offset_{0.0f};
      bool reversed_{false};
      bool answered_{false};
      bool seen_{false};
      uint8_t status_{0};
      uint16_t raw_{0};
      int misses_{0};
      uint32_t errors_{0};
};

}  // namespace rotator_controller
}  // namespace esphome
