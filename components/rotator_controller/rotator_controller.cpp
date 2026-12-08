
#include "rotator_controller.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"

namespace esphome {
namespace rotator_controller {

static const char *const TAG = "rotator_controller";

void RotatorReqNumber::control(float value) {
   if (this->is_az_) this->parent_->set_reqAz(value);
   else              this->parent_->set_reqEl(value);
   this->publish_state(value);
}

void RotatorModeSelect::control(const std::string &value) {
   this->parent_->set_state(value);
   this->publish_state(value);
}

void RotatorCalibSwitch::write_state(bool value) {
   this->parent_->set_calib_enable(value);
   this->publish_state(value);
}

RotatorState RotatorController::state_from_string(const std::string &s) {
   if (s == "Network")   return RotatorState::NETWORK;
   if (s == "Manual")    return RotatorState::MANUAL;
   if (s == "Park")      return RotatorState::PARK;
   if (s == "Unwind")    return RotatorState::UNWIND;
   if (s == "Raise")     return RotatorState::RAISE;
   if (s == "Lower")     return RotatorState::LOWER;
   if (s == "RotateCW")  return RotatorState::ROTATE_CW;
   if (s == "RotateCCW") return RotatorState::ROTATE_CCW;
   if (s == "ResetWind") return RotatorState::RESET_WIND;
   return RotatorState::STOPPED;
}

std::string RotatorController::state_to_string(RotatorState state) {
   switch (state) {
      case RotatorState::NETWORK:    return "Network";
      case RotatorState::MANUAL:     return "Manual";
      case RotatorState::PARK:       return "Park";
      case RotatorState::UNWIND:     return "Unwind";
      case RotatorState::RAISE:      return "Raise";
      case RotatorState::LOWER:      return "Lower";
      case RotatorState::ROTATE_CW:  return "RotateCW";
      case RotatorState::ROTATE_CCW: return "RotateCCW";
      case RotatorState::RESET_WIND: return "ResetWind";
      default:                       return "Stopped";
   }
}

void RotatorController::setup() {
   this->lsm_ = new Lsm(this->alpha_,  this->cal_md_,
                        this->cal_me_, this->cal_ms_,
                        this->cal_ge_, this->cal_gs_,
                        this, true, this->lsm303d_address_);

   this->wind_ = 0.0;
   this->lastAz_ = 0.0;
   this->netAz_ = 0.0;
   this->netEl_ = 0.0;
   this->reqAz_ = 0.0;
   this->reqEl_ = 0.0;
   this->updateCnt_ = 0;

   this->netState_ = false;
   this->state_ = RotatorState::STOPPED;
   this->calibEnable_ = false;
}

float RotatorController::compute_output(float req, float cur, output::FloatOutput *fwdOut, output::FloatOutput *revOut) {
   float error;
   bool rev;
   float spd;

   error = req - cur;

   if (error < -180.0) error += 360.0;
   if (error > 180.0) error -= 360.0;

   rev = (error < 0);
   error = abs(error);

   if (error < this->errorMin_) spd = 0.0;
   else if (error > this->errorMax_) spd = 1.0;
   else spd = constrain(((error - this->errorMin_) * this->errorGain_), 0.0, 1.0);

   if ( spd != 0.0f && spd < this->minSpeed_ ) spd = this->minSpeed_;

   if ( rev ) {
      fwdOut->set_level(0.0);
      revOut->set_level(spd);
      return -1.0 * spd;
   } else {
      fwdOut->set_level(spd);
      revOut->set_level(0.0);
      return spd;
   }
}

void RotatorController::update() {
   float diffAz;
   float spdAz = 0.0;
   float spdEl = 0.0;

   if ( this->calibEnable_ ) {
      this->lsm_->calibrate();
      this->state_ = RotatorState::STOPPED;
   }
   else {
      this->lsm_->update();
      this->lsm_->calReset();
   }

   diffAz = this->lsm_->getAZ() - this->lastAz_;
   this->lastAz_ = this->lsm_->getAZ();

   if ( diffAz < -180.0 ) diffAz += 360.0;
   if ( diffAz > 180.0 ) diffAz -= 360.0;
   this->wind_ += diffAz;

   if ( abs(this->wind_) < 45 ) this->wind_ = this->lsm_->getAZ();

   // Choose Network Source
   if ( this->state_ == RotatorState::NETWORK ) {
       this->reqAz_ = this->netAz_;
       this->reqEl_ = this->netEl_;
   }

   // Tracking Mode
   if ( this->state_ == RotatorState::NETWORK || this->state_ == RotatorState::MANUAL ) {
      spdAz = compute_output(this->reqAz_, this->lsm_->getAZ(), this->azFwdOut_, this->azRevOut_);
      spdEl = compute_output(this->reqEl_, this->lsm_->getEL(), this->elFwdOut_, this->elRevOut_);

      if ( abs(this->wind_) > this->windMax_ && this->lsm_->getEL() < 5.0 ) this->state_ = RotatorState::UNWIND;
   }

   // Park or Unwind
   if ( this->state_ == RotatorState::PARK || this->state_ == RotatorState::UNWIND ) {

      if ( this->wind_ > 90.0 ) spdAz = compute_output(-180.0, 0.0, this->azFwdOut_, this->azRevOut_);
      else if ( this->wind_ < -90.0 ) spdAz = compute_output(180.0, 0.0, this->azFwdOut_, this->azRevOut_);
      else spdAz = compute_output(0.0, this->lsm_->getAZ(), this->azFwdOut_, this->azRevOut_);

      if ( this->state_ == RotatorState::PARK ) spdEl = compute_output(45.0, this->lsm_->getEL(), this->elFwdOut_, this->elRevOut_);
      else spdEl = compute_output(this->reqEl_, this->lsm_->getEL(), this->elFwdOut_, this->elRevOut_);

      if ( spdAz == 0.0 && spdEl == 0.0 ) {
         if ( this->state_ == RotatorState::PARK ) this->state_ = RotatorState::STOPPED;
         else this->state_ = RotatorState::NETWORK;
      }
   }

   // Direct Controls
   if ( this->state_ == RotatorState::RAISE ) {
      spdAz = compute_output(0.0, 0.0, this->azFwdOut_, this->azRevOut_);
      spdEl = compute_output(180.0, 0.0, this->elFwdOut_, this->elRevOut_);
   }
   if ( this->state_ == RotatorState::LOWER ) {
      spdAz = compute_output(0.0, 0.0, this->azFwdOut_, this->azRevOut_);
      spdEl = compute_output(-180.0, 0.0, this->elFwdOut_, this->elRevOut_);
   }
   if ( this->state_ == RotatorState::ROTATE_CW ) {
      spdAz = compute_output(180.0, 0.0, this->azFwdOut_, this->azRevOut_);
      spdEl = compute_output(0.0, 0.0, this->elFwdOut_, this->elRevOut_);
   }
   if ( this->state_ == RotatorState::ROTATE_CCW ) {
      spdAz = compute_output(-180.0, 0.0, this->azFwdOut_, this->azRevOut_);
      spdEl = compute_output(0.0, 0.0, this->elFwdOut_, this->elRevOut_);
   }

   // Reset Wind
   if ( this->state_ == RotatorState::RESET_WIND ) {
      this->wind_ = this->lsm_->getAZ();
      this->state_ = RotatorState::STOPPED;
   }

   // Elevation sanity check
   if ( ( this->lsm_->getEL() > 90.0 && spdEl > 0.0 )  ||
        ( this->lsm_->getEL() < -5.0  && spdEl < 0.0 ) ) this->state_ = RotatorState::STOPPED;

   // Wind sanity check
   if ( abs(this->wind_) > this->windMax_ + 180 ) {
      if ( ( this->wind_ > 0.0 && spdAz > 0.0 ) ||
           ( this->wind_ < 0.0 && spdAz < 0.0 ) ) this->state_ = RotatorState::STOPPED;
   }

   // Network disconnect
   if ( this->state_ == RotatorState::NETWORK && !this->netState_ ) this->state_ = RotatorState::STOPPED;

   // Stopped
   if ( this->state_ == RotatorState::STOPPED || this->lsm_->getValidCount() < 10 ) {
      spdAz = compute_output(0.0, 0.0, this->azFwdOut_, this->azRevOut_);
      spdEl = compute_output(0.0, 0.0, this->elFwdOut_, this->elRevOut_);
   }

   // Report status
   if ( ++this->updateCnt_ >= this->reportCount_ ) {
       this->updateCnt_ = 0;
       this->curAz_->publish_state(this->lsm_->getAZ());
       this->curEl_->publish_state(this->lsm_->getEL());
       this->spdAz_->publish_state(spdAz);
       this->spdEl_->publish_state(spdEl);
       this->windAz_->publish_state(this->wind_);
       this->resetCount_->publish_state(this->lsm_->getResetCount());
       this->validCount_->publish_state(this->lsm_->getValidCount());
       this->errorCount_->publish_state(this->lsm_->getErrorCount());
       this->calibCount_->publish_state(this->lsm_->getCalibCount());
       this->calibString_->publish_state(this->lsm_->getCalString());
       if (this->req_az_number_) this->req_az_number_->publish_state(this->reqAz_);
       if (this->req_el_number_) this->req_el_number_->publish_state(this->reqEl_);
       if (this->mode_select_)   this->mode_select_->publish_state(state_to_string(this->state_));
       if (this->calib_switch_)  this->calib_switch_->publish_state(this->calibEnable_);
   }
}

void RotatorController::dump_config() {
   ESP_LOGCONFIG(TAG, "Rotator Controller:");
   LOG_SENSOR("   ", "Cur Az", this->curAz_);
   LOG_SENSOR("   ", "Cur El", this->curEl_);
   LOG_SENSOR("   ", "Wind Az", this->windAz_);
   LOG_SENSOR("   ", "Spd Az", this->spdAz_);
   LOG_SENSOR("   ", "Spd El", this->spdEl_);
   LOG_SENSOR("   ", "Reset Count", this->resetCount_);
   LOG_SENSOR("   ", "Valid Count", this->validCount_);
   LOG_SENSOR("   ", "Error Count", this->errorCount_);
   LOG_SENSOR("   ", "Calib Count", this->calibCount_);
   LOG_TEXT_SENSOR("   ", "Calib String", this->calibString_);
   LOG_I2C_DEVICE(this);
}

}}
