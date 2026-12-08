#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/automation.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/output/float_output.h"
#include "esphome/components/number/number.h"
#include "esphome/components/select/select.h"
#include "esphome/components/switch/switch.h"

#include "lsm.h"

namespace esphome {
namespace rotator_controller {

enum class RotatorState {
   STOPPED,
   NETWORK,
   MANUAL,
   PARK,
   UNWIND,
   RAISE,
   LOWER,
   ROTATE_CW,
   ROTATE_CCW,
   RESET_WIND,
};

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

class RotatorController : public PollingComponent, public i2c::I2CDevice {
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

      void set_report_count(float count) { this->reportCount_ = count; }
      void set_alpha(float alpha)   { this->alpha_  = alpha; }
      void set_cal_md(float cal_md) { this->cal_md_ = cal_md; }

      void set_cal_me(float i, float j, float k) { this->cal_me_ = Vec(i, j, k); }
      void set_cal_ms(float i, float j, float k) { this->cal_ms_ = Vec(i, j, k); }
      void set_cal_ge(float i, float j, float k) { this->cal_ge_ = Vec(i, j, k); }
      void set_cal_gs(float i, float j, float k) { this->cal_gs_ = Vec(i, j, k); }

      void set_error_min(float errorMin) { this->errorMin_ = errorMin; }
      void set_error_max(float errorMax) { this->errorMax_ = errorMax; }
      void set_error_gain(float errorGain) { this->errorGain_ = errorGain; }
      void set_min_speed(float minSpeed) { this->minSpeed_ = minSpeed; }

      void set_wind_max(float windMax) { this->windMax_ = windMax; }
      void set_lsm303d_address(uint8_t addr) { this->lsm303d_address_ = addr; }

      void set_reqAz(float reqAz) { this->reqAz_ = reqAz; }
      void set_reqEl(float reqEl) { this->reqEl_ = reqEl; }

      float get_reqEl() { return this->reqEl_; }
      float get_reqAz() { return this->reqAz_; }

      float get_curAz() { return this->lsm_ ? this->lsm_->getAZ() : 0.0f; }
      float get_curEl() { return this->lsm_ ? this->lsm_->getEL() : 0.0f; }

      void set_netAz(float netAz) { this->netAz_ = netAz; }
      void set_netEl(float netEl) { this->netEl_ = netEl; }
      void set_net_state(bool netSt) { this->netState_ = netSt; }

      void set_state(const std::string &st) { this->state_ = state_from_string(st); }
      std::string get_state() { return state_to_string(this->state_); }

      void set_calib_enable(bool calEn) { this->calibEnable_ = calEn; }
      bool get_calib_enable() { return this->calibEnable_; }

      void setup() override;
      void dump_config() override;
      void update() override;

      static RotatorState state_from_string(const std::string &s);
      static std::string state_to_string(RotatorState state);

   protected:

      float compute_output(float req, float cur, output::FloatOutput *fwdOut, output::FloatOutput *revOut);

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

      RotatorReqNumber  *req_az_number_{nullptr};
      RotatorReqNumber  *req_el_number_{nullptr};
      RotatorModeSelect *mode_select_{nullptr};
      RotatorCalibSwitch *calib_switch_{nullptr};

      output::FloatOutput *azFwdOut_;
      output::FloatOutput *azRevOut_;
      output::FloatOutput *elFwdOut_;
      output::FloatOutput *elRevOut_;

      RotatorState state_;

      uint32_t updateCnt_;
      uint32_t reportCount_;

      float wind_;
      float lastAz_;
      float alpha_;
      float cal_md_;

      float errorMax_;
      float errorMin_;
      float errorGain_;
      float minSpeed_;

      float windMax_;

      float netAz_;
      float netEl_;
      bool  netState_;
      float reqAz_;
      float reqEl_;

      bool calibEnable_;

      Lsm *lsm_;
      uint8_t lsm303d_address_{0x1E};

      Vec cal_me_;
      Vec cal_ms_;
      Vec cal_ge_;
      Vec cal_gs_;
};

}  // namespace rotator_controller
}  // namespace esphome
