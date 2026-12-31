
#include "rotator_controller.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"

#include <cmath>

namespace esphome {
namespace rotator_controller {

static const char *const TAG = "rotator_controller";

// The saved wind may be off by up to 180 degrees after a power cut and still be
// recovered from the azimuth, so saving every 90 is enough while turning.
static const float SAVE_TRAVEL = 90.0f;
static const float SAVE_IDLE_TRAVEL = 2.0f;
static const uint32_t SAVE_IDLE_MS = 10000;

void RotatorReqNumber::control(float value) {
   if (this->is_az_) this->parent_->set_reqAz(value);
   else              this->parent_->set_reqEl(value);
   this->publish_state(value);
}

void RotatorModeSelect::control(const std::string &value) {
   if (!this->parent_->set_state(value)) ESP_LOGW(TAG, "Mode %s refused", value.c_str());
   this->publish_state(this->parent_->get_state());
}

void RotatorResetButton::press_action() { this->parent_->reset_fault(); }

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
   if (s == "Fault")     return RotatorState::FAULT;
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
      case RotatorState::FAULT:      return "Fault";
      default:                       return "Stopped";
   }
}

void RotatorController::setup() {
   this->lsm_ = new Lsm(this->alpha_,  this->cal_md_,
                        this->cal_me_, this->cal_ms_,
                        this->cal_ge_, this->cal_gs_,
                        this, true, this->lsm303d_address_);

   if (this->encoder_) this->cfg_.azKey = this->encoder_->key();
   this->core_ = new RotatorCore(this->cfg_);

   this->pref_ = global_preferences->make_preference<RotatorSaved>(fnv1_hash("rotator_controller"));
   if (this->pref_.load(&this->saved_)) this->core_->guard().restore(this->saved_);
   this->saved_ = this->core_->guard().snapshot();

#ifdef USE_OTA_STATE_LISTENER
   ota::get_global_ota_callback()->add_global_state_listener(this);
#endif

   this->lastUpdate_ = millis();
   this->idleSince_ = this->lastUpdate_;
}

bool RotatorController::set_state(const std::string &st) {
   return this->core_ && this->core_->request(state_from_string(st));
}

bool RotatorController::command_net(float az, float el) {
   if (!this->core_) return false;
   bool ok = this->core_->can_track();
   if (ok) this->core_->set_net(az, el);
   this->core_->set_net_state(ok);
   return ok;
}

void RotatorController::reset_fault() {
   if (!this->core_) return;
   ESP_LOGW(TAG, "Fault reset");
   this->core_->reset_fault();
   // The chip may have lost its settings while still answering
   if (!this->core_->guard().sensor_ok()) this->lsm_->reinit();
}

void RotatorController::drive(float spd, output::FloatOutput *fwdOut, output::FloatOutput *revOut) {
   // Release one side before driving the other
   if (spd < 0.0f) {
      fwdOut->set_level(0.0f);
      revOut->set_level(-spd);
   } else {
      revOut->set_level(0.0f);
      fwdOut->set_level(spd);
   }
}

void RotatorController::save() {
   this->saved_ = this->core_->guard().snapshot();
   this->pref_.save(&this->saved_);
   global_preferences->sync();
   // The antenna can turn with the motors off, pushed by wind or by hand. Wait
   // again before the next idle save, or every tick of that wears the flash.
   this->idleSince_ = millis();
}

void RotatorController::save_if_needed(bool moving) {
   RotatorSaved now = this->core_->guard().snapshot();
   float travel = std::fabs(now.wind - this->saved_.wind);

   if (moving) this->idleSince_ = millis();
   bool idle = (millis() - this->idleSince_) > SAVE_IDLE_MS;

   if (now.fault != this->saved_.fault || now.windVerified != this->saved_.windVerified ||
       travel >= SAVE_TRAVEL || (idle && travel > SAVE_IDLE_TRAVEL)) this->save();
}

void RotatorController::on_shutdown() { this->stop_and_save(); }

#ifdef USE_OTA_STATE_LISTENER
// update() does not run during an upload, so nothing would stop the motors
void RotatorController::on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *component) {
   if (state == ota::OTA_STARTED) this->stop_and_save();
}
#endif

void RotatorController::stop_and_save() {
   if (!this->core_) return;
   this->core_->request(RotatorState::STOPPED);
   this->drive(0.0f, this->azFwdOut_, this->azRevOut_);
   this->drive(0.0f, this->elFwdOut_, this->elRevOut_);
   this->save();
}

void RotatorController::update() {
   RotatorDrive spd;
   uint32_t now = millis();
   float dt = (now - this->lastUpdate_) / 1000.0f;
   this->lastUpdate_ = now;

   RotatorFault before = this->core_->guard().fault();

   if ( this->encoder_ ) this->encoder_->read();

   if ( this->calibEnable_ ) {
      this->lsm_->calibrate();
      this->core_->suspend();
   }
   else {
      this->lsm_->update();
      this->lsm_->calReset();

      RotatorSample sample;
      sample.valid = this->lsm_->getValidCount() >= 10;
      sample.az = this->lsm_->getAZ();
      sample.el = this->lsm_->getEL();
      sample.field = this->lsm_->getField();
      if ( this->encoder_ ) {
         // Only the elevation still comes from the boom sensor. Its magnetic
         // field no longer matters, so report one that is always in range.
         sample.valid = sample.valid && this->encoder_->valid();
         sample.az = this->encoder_->azimuth();
         sample.field = (this->cfg_.fieldMin + this->cfg_.fieldMax) / 2.0f;
      }
      spd = this->core_->step(dt, sample);
   }

   this->drive(spd.az, this->azFwdOut_, this->azRevOut_);
   this->drive(spd.el, this->elFwdOut_, this->elRevOut_);

   const RotatorGuard &guard = this->core_->guard();
   RotatorFault fault = guard.fault();
   if ( fault != before && fault != RotatorFault::NONE )
      ESP_LOGE(TAG, "Fault: %s, az %.1f, wind %.1f", fault_to_string(fault), guard.fault_az(), guard.fault_wind());

   this->save_if_needed(spd.az != 0.0f || spd.el != 0.0f);

   // Report status. Current AZ and EL are the sensor's own reading, trusted or not.
   if ( ++this->updateCnt_ >= this->reportCount_ || fault != before ) {
       this->updateCnt_ = 0;
       if (this->encoder_) {
          this->curAz_->publish_state(this->encoder_->valid() ? this->encoder_->azimuth() : NAN);
          this->encoder_->publish(this->lsm_->getAZ());
       }
       else this->curAz_->publish_state(this->lsm_->getAZ());
       this->curEl_->publish_state(this->lsm_->getEL());
       this->spdAz_->publish_state(spd.az);
       this->spdEl_->publish_state(spd.el);
       this->windAz_->publish_state(guard.wind());
       this->resetCount_->publish_state(this->lsm_->getResetCount());
       this->validCount_->publish_state(this->lsm_->getValidCount());
       this->errorCount_->publish_state(this->lsm_->getErrorCount());
       this->calibCount_->publish_state(this->lsm_->getCalibCount());
       this->calibString_->publish_state(this->lsm_->getCalString());
       this->faultSensor_->publish_state(fault != RotatorFault::NONE);
       this->faultReason_->publish_state(fault_to_string(fault));
       this->windVerified_->publish_state(guard.wind_verified());
       this->sensorCheck_->publish_state(this->lsm_->checkSettings());
       this->magField_->publish_state(this->lsm_->getField());
       this->magDip_->publish_state(this->lsm_->getDip());
       this->magX_->publish_state(this->lsm_->getMX());
       this->magY_->publish_state(this->lsm_->getMY());
       this->magZ_->publish_state(this->lsm_->getMZ());
       if (this->req_az_number_) this->req_az_number_->publish_state(this->core_->req_az());
       if (this->req_el_number_) this->req_el_number_->publish_state(this->core_->req_el());
       if (this->mode_select_)   this->mode_select_->publish_state(this->get_state());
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
   LOG_BINARY_SENSOR("   ", "Fault", this->faultSensor_);
   LOG_BINARY_SENSOR("   ", "Wind Verified", this->windVerified_);
   LOG_TEXT_SENSOR("   ", "Fault Reason", this->faultReason_);
   LOG_TEXT_SENSOR("   ", "Sensor Check", this->sensorCheck_);
   LOG_SENSOR("   ", "Mag Field", this->magField_);
   ESP_LOGCONFIG(TAG, "   Field limits: %.2f to %.2f", this->cfg_.fieldMin, this->cfg_.fieldMax);
   LOG_I2C_DEVICE(this);
   if (this->encoder_) this->encoder_->dump_config(TAG);
}

}}
