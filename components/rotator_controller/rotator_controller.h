#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/automation.h"
#include "esphome/core/preferences.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/output/float_output.h"
#include "esphome/components/number/number.h"
#include "esphome/components/select/select.h"
#include "esphome/components/switch/switch.h"

#ifdef USE_OTA_STATE_LISTENER
#include "esphome/components/ota/ota_backend.h"
#endif

#include "az_encoder.h"
#include "lsm.h"
#include "rotator_core.h"

namespace esphome {
namespace rotator_controller {

// Forward declaration so sub-classes can reference the controller
class RotatorController;

class RotatorReqNumber : public number::Number, public Component {
   public:
      void set_parent(RotatorController *parent) { this->parent_ = parent; }
      void set_is_az(bool is_az) { this->is_az_ = is_az; }
      void control(float value) override;
   protected:
      RotatorController *parent_{nullptr};
      bool is_az_{true};
};

class RotatorModeSelect : public select::Select, public Component {
   public:
      void set_parent(RotatorController *parent) { this->parent_ = parent; }
      void control(const std::string &value) override;
   protected:
      RotatorController *parent_{nullptr};
};

class RotatorCalibSwitch : public switch_::Switch, public Component {
   public:
      void set_parent(RotatorController *parent) { this->parent_ = parent; }
      void write_state(bool value) override;
   protected:
      RotatorController *parent_{nullptr};
};

class RotatorResetButton : public button::Button, public Component {
   public:
      void set_parent(RotatorController *parent) { this->parent_ = parent; }
   protected:
      void press_action() override;
      RotatorController *parent_{nullptr};
};

class RotatorController : public PollingComponent, public i2c::I2CDevice
#ifdef USE_OTA_STATE_LISTENER
   , public ota::OTAGlobalStateListener
#endif
{
   public:

      void set_curAz_sensor(sensor::Sensor *curAz) { this->curAz_ = curAz; }
      void set_curEl_sensor(sensor::Sensor *curEl) { this->curEl_ = curEl; }

      void set_spdAz_sensor(sensor::Sensor *spdAz) { this->spdAz_ = spdAz; }
      void set_spdEl_sensor(sensor::Sensor *spdEl) { this->spdEl_ = spdEl; }

      void set_az_fwd_output(output::FloatOutput *azFwdOut) { this->azFwdOut_ = azFwdOut; }
      void set_az_rev_output(output::FloatOutput *azRevOut) { this->azRevOut_ = azRevOut; }
      void set_el_fwd_output(output::FloatOutput *elFwdOut) { this->elFwdOut_ = elFwdOut; }
      void set_el_rev_output(output::FloatOutput *elRevOut) { this->elRevOut_ = elRevOut; }

      void set_windAz_sensor(sensor::Sensor *windAz) { this->windAz_ = windAz; }

      void set_resetCount_sensor(sensor::Sensor *resetCount) { this->resetCount_ = resetCount; }
      void set_validCount_sensor(sensor::Sensor *validCount) { this->validCount_ = validCount; }
      void set_errorCount_sensor(sensor::Sensor *errorCount) { this->errorCount_ = errorCount; }

      void set_calibCount_sensor(sensor::Sensor *calibCount) { this->calibCount_ = calibCount; }
      void set_calibString_sensor(text_sensor::TextSensor *calibString) { this->calibString_ = calibString; }

      void set_req_az_number(RotatorReqNumber *num) { this->req_az_number_ = num; }
      void set_req_el_number(RotatorReqNumber *num) { this->req_el_number_ = num; }
      void set_mode_select(RotatorModeSelect *sel) { this->mode_select_ = sel; }
      void set_calib_switch(RotatorCalibSwitch *sw) { this->calib_switch_ = sw; }

      void set_fault_sensor(binary_sensor::BinarySensor *s) { this->faultSensor_ = s; }
      void set_wind_verified_sensor(binary_sensor::BinarySensor *s) { this->windVerified_ = s; }
      void set_fault_reason_sensor(text_sensor::TextSensor *s) { this->faultReason_ = s; }
      void set_sensor_check_sensor(text_sensor::TextSensor *s) { this->sensorCheck_ = s; }
      void set_mag_field_sensor(sensor::Sensor *s) { this->magField_ = s; }
      void set_mag_dip_sensor(sensor::Sensor *s) { this->magDip_ = s; }
      void set_mag_x_sensor(sensor::Sensor *s) { this->magX_ = s; }
      void set_mag_y_sensor(sensor::Sensor *s) { this->magY_ = s; }
      void set_mag_z_sensor(sensor::Sensor *s) { this->magZ_ = s; }

      void set_report_count(float count) { this->reportCount_ = count; }
      void set_alpha(float alpha)   { this->alpha_  = alpha; }
      void set_cal_md(float cal_md) { this->cal_md_ = cal_md; }

      void set_cal_me(float i, float j, float k) { this->cal_me_ = Vec(i, j, k); }
      void set_cal_ms(float i, float j, float k) { this->cal_ms_ = Vec(i, j, k); }
      void set_cal_ge(float i, float j, float k) { this->cal_ge_ = Vec(i, j, k); }
      void set_cal_gs(float i, float j, float k) { this->cal_gs_ = Vec(i, j, k); }

      void set_error_min(float errorMin) { this->cfg_.errorMin = errorMin; }
      void set_error_max(float errorMax) { this->cfg_.errorMax = errorMax; }
      void set_error_gain(float errorGain) { this->cfg_.errorGain = errorGain; }
      void set_min_speed(float minSpeed) { this->cfg_.minSpeed = minSpeed; }

      void set_wind_max(float windMax) { this->cfg_.windMax = windMax; }
      void set_field_min(float fieldMin) { this->cfg_.fieldMin = fieldMin; }
      void set_field_max(float fieldMax) { this->cfg_.fieldMax = fieldMax; }
      // Optional. Without one the azimuth comes from the magnetometer.
      void set_az_encoder(AzEncoder *encoder) { this->encoder_ = encoder; }
      void set_lsm303d_address(uint8_t addr) { this->lsm303d_address_ = addr; }

      void set_reqAz(float reqAz) { if (this->core_) this->core_->set_req(reqAz, this->core_->req_el()); }
      void set_reqEl(float reqEl) { if (this->core_) this->core_->set_req(this->core_->req_az(), reqEl); }

      float get_reqEl() { return this->core_ ? this->core_->req_el() : 0.0f; }
      float get_reqAz() { return this->core_ ? this->core_->req_az() : 0.0f; }

      // The last position that can be trusted
      float get_curAz() { return this->core_ ? this->core_->guard().az() : 0.0f; }
      float get_curEl() { return this->core_ ? this->core_->guard().el() : 0.0f; }

      // A network client commands a position. Returns false if it is refused:
      // a fault is latched, or the wind count is not verified.
      bool command_net(float az, float el);
      void set_net_state(bool netSt) { if (this->core_) this->core_->set_net_state(netSt); }

      // Returns false if the mode is not allowed now.
      bool set_state(const std::string &st);
      std::string get_state() { return state_to_string(this->core_ ? this->core_->state() : RotatorState::STOPPED); }

      void reset_fault();

      void set_calib_enable(bool calEn) { this->calibEnable_ = calEn; }
      bool get_calib_enable() { return this->calibEnable_; }

      void setup() override;
      void dump_config() override;
      void update() override;
      void on_shutdown() override;
#ifdef USE_OTA_STATE_LISTENER
      void on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *component) override;
#endif

      static RotatorState state_from_string(const std::string &s);
      static std::string state_to_string(RotatorState state);

   protected:

      void drive(float spd, output::FloatOutput *fwdOut, output::FloatOutput *revOut);
      void stop_and_save();
      void save_if_needed(bool moving);
      void save();

      sensor::Sensor *curAz_{nullptr};
      sensor::Sensor *curEl_{nullptr};
      sensor::Sensor *spdAz_{nullptr};
      sensor::Sensor *spdEl_{nullptr};
      sensor::Sensor *windAz_{nullptr};
      sensor::Sensor *resetCount_{nullptr};
      sensor::Sensor *validCount_{nullptr};
      sensor::Sensor *errorCount_{nullptr};

      sensor::Sensor *calibCount_{nullptr};
      text_sensor::TextSensor *calibString_{nullptr};

      binary_sensor::BinarySensor *faultSensor_{nullptr};
      binary_sensor::BinarySensor *windVerified_{nullptr};
      text_sensor::TextSensor *faultReason_{nullptr};
      text_sensor::TextSensor *sensorCheck_{nullptr};
      sensor::Sensor *magField_{nullptr};
      sensor::Sensor *magDip_{nullptr};
      sensor::Sensor *magX_{nullptr};
      sensor::Sensor *magY_{nullptr};
      sensor::Sensor *magZ_{nullptr};

      RotatorReqNumber  *req_az_number_{nullptr};
      RotatorReqNumber  *req_el_number_{nullptr};
      RotatorModeSelect *mode_select_{nullptr};
      RotatorCalibSwitch *calib_switch_{nullptr};

      output::FloatOutput *azFwdOut_;
      output::FloatOutput *azRevOut_;
      output::FloatOutput *elFwdOut_;
      output::FloatOutput *elRevOut_;

      RotatorConfig cfg_;
      RotatorCore *core_{nullptr};

      ESPPreferenceObject pref_;
      RotatorSaved saved_{};
      uint32_t idleSince_{0};

      uint32_t updateCnt_{0};
      uint32_t reportCount_;
      uint32_t lastUpdate_{0};

      float alpha_;
      float cal_md_;

      bool calibEnable_{false};

      AzEncoder *encoder_{nullptr};
      Lsm *lsm_{nullptr};
      uint8_t lsm303d_address_{0x1E};

      Vec cal_me_;
      Vec cal_ms_;
      Vec cal_ge_;
      Vec cal_gs_;
};

}  // namespace rotator_controller
}  // namespace esphome
