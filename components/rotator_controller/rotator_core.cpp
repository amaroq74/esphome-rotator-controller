// rotator_core.cpp - Pointing loop, cable wind tracking and motion protection.
// SPDX-License-Identifier: GPL-3.0-or-later

#include "rotator_core.h"

#include <algorithm>
#include <cmath>

namespace esphome {
namespace rotator_controller {

// Output levels above this count as full drive.
static constexpr float FULL_DRIVE = 0.9f;

// Azimuth travel against the command that makes a stall a wrong way fault.
static constexpr float WRONG_WAY_TRAVEL = 10.0f;

// Shortest time used for rate limits. After a delay two ticks can come close
// together, and each still carries a full step of motion.
static constexpr float MIN_RATE_TIME = 0.1f;

static float wrap180(float deg) {
   deg = std::fmod(deg, 360.0f);
   if (deg > 180.0f) deg -= 360.0f;
   if (deg < -180.0f) deg += 360.0f;
   return deg;
}

static bool is_full(float spd) { return std::fabs(spd) > FULL_DRIVE; }

const char *fault_to_string(RotatorFault fault) {
   switch (fault) {
      case RotatorFault::NONE:         return "None";
      case RotatorFault::AZ_SENSOR:    return "Azimuth sensor";
      case RotatorFault::AZ_STALL:     return "Azimuth stall";
      case RotatorFault::EL_STALL:     return "Elevation stall";
      case RotatorFault::AZ_WRONG_WAY: return "Azimuth wrong way";
      case RotatorFault::UNWIND_LIMIT: return "Unwind limit";
   }
   return "Unknown";
}

// RotatorGuard

void RotatorGuard::sense(float dt, const RotatorSample &s) {
   this->deltaAz_ = 0.0f;
   this->deltaEl_ = 0.0f;

   bool usable = s.valid && std::isfinite(s.az) && std::isfinite(s.el) && std::isfinite(s.field);
   bool jumped = false;
   float rateTime = std::max(dt, MIN_RATE_TIME);

   if (usable) {
      if (this->haveEl_ && std::fabs(s.el - this->el_) <= this->cfg_.elMaxRate * rateTime) this->deltaEl_ = s.el - this->el_;
      this->el_ = s.el;
      this->haveEl_ = true;

      jumped = this->haveRaw_ && std::fabs(wrap180(s.az - this->rawAz_)) > this->cfg_.maxRate * rateTime;
      this->rawAz_ = s.az;
      this->haveRaw_ = true;

      if (s.field < this->cfg_.fieldMin || s.field > this->cfg_.fieldMax) ++this->badField_;
      else this->badField_ = 0;
   }

   if (this->ok_) {
      if (!usable || jumped || this->badField_ > 1) {
         this->ok_ = false;
         this->badTime_ = 0.0f;
         this->goodTime_ = 0.0f;
      }
      else if (this->badField_ == 0) {
         // The field is unfiltered: a single bad sample is skipped, not a dropout
         this->deltaAz_ = wrap180(s.az - this->az_);
         this->az_ = s.az;
         this->wind_ += this->deltaAz_;
      }
      return;
   }

   // Not trusted. After a short dropout the reading must come back near where
   // it was; the motors have been off. After a long one, or at startup, any
   // steady reading is the new position.
   bool brief = this->everOk_ && !this->acked_ && this->badTime_ <= this->cfg_.holdTime;
   bool good = usable && !jumped && this->badField_ == 0;
   if (good && brief) good = std::fabs(wrap180(s.az - this->az_)) <= this->cfg_.resumeRange;

   this->badTime_ += dt;
   this->goodTime_ = good ? this->goodTime_ + dt : 0.0f;

   // A latched fault freezes the position and wind until it is reset
   bool frozen = this->everOk_ && !brief && this->fault_ != RotatorFault::NONE;

   if (!frozen && this->goodTime_ >= (brief ? this->cfg_.resumeTime : this->cfg_.anchorTime)) {
      this->wind_ += wrap180(s.az - this->az_);
      this->az_ = s.az;
      this->ok_ = true;
      this->everOk_ = true;
      this->acked_ = false;
      return;
   }

   if (this->everOk_ && this->badTime_ > this->cfg_.holdTime) this->windVerified_ = false;

   if (!this->acked_ && this->badTime_ > (this->everOk_ ? this->cfg_.holdTime : this->cfg_.startupTime))
      this->trip(RotatorFault::AZ_SENSOR);
}

bool RotatorGuard::Stall::update(float dt, float spd, float delta, float need, float full, float slow) {
   if (spd == 0.0f) {
      this->dir = 0;
      return false;
   }

   int dir = spd > 0.0f ? 1 : -1;
   if (dir != this->dir) *this = Stall{dir};

   // Measured from the furthest back-slide, so a gust that shoves the antenna
   // back does not have to be recovered in time, only turned around.
   this->travel += dir * delta;
   this->base = std::min(this->base, this->travel);
   this->used += dt / (is_full(spd) ? full : slow);

   if (this->travel - this->base >= need) {
      this->base = this->travel;
      this->used = 0.0f;
   }
   return this->used >= 1.0f;
}

void RotatorGuard::track(float dt, float spdAz, float spdEl) {
   if (this->fault_ != RotatorFault::NONE) return;

   // A short dropout only pauses the motors. Keep what was counted so far, or
   // a reading that drops out now and then would never let a stall add up.
   if (!this->ok_ && !this->acked_) return;

   // With the azimuth unusable there is nothing to compare the drive with
   float az = this->ok_ ? spdAz : 0.0f;

   if (az == 0.0f) this->behind_ = 0.0f;
   else {
      // Not cleared when the direction reverses: a bad reading can make the
      // drive hunt back and forth forever without a stall.
      float expect = is_full(az) ? this->cfg_.azRateFull : this->cfg_.azRateSlow;
      float moved = az > 0.0f ? this->deltaAz_ : -this->deltaAz_;
      this->behind_ = std::max(0.0f, this->behind_ + expect * dt - moved);
   }

   if (this->stallAz_.update(dt, az, this->deltaAz_, this->cfg_.azStallTravel, this->cfg_.azStallFull, this->cfg_.azStallSlow))
      this->trip(this->stallAz_.travel < -WRONG_WAY_TRAVEL ? RotatorFault::AZ_WRONG_WAY : RotatorFault::AZ_STALL);

   if (this->behind_ > this->cfg_.azBudget) this->trip(RotatorFault::AZ_WRONG_WAY);

   if (this->stallEl_.update(dt, spdEl, this->deltaEl_, this->cfg_.elStallTravel, this->cfg_.elStallFull, this->cfg_.elStallSlow))
      this->trip(RotatorFault::EL_STALL);
}

void RotatorGuard::trip(RotatorFault fault) {
   if (this->fault_ != RotatorFault::NONE) return;  // Keep the first cause
   this->fault_ = fault;
   this->faultAz_ = this->az_;
   this->faultWind_ = this->wind_;
   if (fault != RotatorFault::EL_STALL) this->windVerified_ = false;
}

void RotatorGuard::reset_fault() {
   if (this->fault_ == RotatorFault::NONE) return;
   this->fault_ = RotatorFault::NONE;
   this->stallAz_ = Stall{};
   this->stallEl_ = Stall{};
   this->behind_ = 0.0f;
   if (!this->ok_) {
      this->acked_ = true;
      this->goodTime_ = 0.0f;
   }
}

bool RotatorGuard::reset_wind() {
   if (!this->ok_) return false;
   this->wind_ = this->az_;
   this->windVerified_ = true;
   return true;
}

void RotatorGuard::reanchor() {
   this->ok_ = false;
   this->everOk_ = false;
   this->haveRaw_ = false;
   this->haveEl_ = false;
   this->badField_ = 0;
   this->badTime_ = 0.0f;
   this->goodTime_ = 0.0f;
}

void RotatorGuard::restore(const RotatorSaved &saved) {
   if (saved.version != ROTATOR_SAVED_VERSION || !std::isfinite(saved.wind)) return;
   this->wind_ = saved.wind;
   this->az_ = wrap180(saved.wind);  // The wind is always the azimuth plus whole turns
   // A count kept with another azimuth source or offset can be wrong by up to half a turn
   this->windVerified_ = saved.windVerified != 0 && saved.azKey == this->cfg_.azKey;
   this->fault_ = static_cast<RotatorFault>(saved.fault);
   this->faultAz_ = saved.faultAz;
   this->faultWind_ = saved.faultWind;
}

RotatorSaved RotatorGuard::snapshot() const {
   RotatorSaved s{};
   s.version = ROTATOR_SAVED_VERSION;
   s.wind = this->wind_;
   s.faultAz = this->faultAz_;
   s.faultWind = this->faultWind_;
   s.fault = static_cast<uint8_t>(this->fault_);
   s.windVerified = this->windVerified_;
   s.azKey = this->cfg_.azKey;
   return s;
}

// RotatorCore

static bool is_automatic(RotatorState state) {
   return state == RotatorState::NETWORK || state == RotatorState::MANUAL ||
          state == RotatorState::PARK || state == RotatorState::UNWIND;
}

float RotatorCore::pointing_speed(float req, float cur) const {
   float error = wrap180(req - cur);
   float size = std::fabs(error);
   float spd;

   if (size < this->cfg_.errorMin) return 0.0f;
   if (size > this->cfg_.errorMax) spd = 1.0f;
   else spd = std::clamp((size - this->cfg_.errorMin) * this->cfg_.errorGain, 0.0f, 1.0f);

   if (spd != 0.0f && spd < this->cfg_.minSpeed) spd = this->cfg_.minSpeed;
   return error < 0.0f ? -spd : spd;
}

bool RotatorCore::can_track() const {
   return this->guard_.fault() == RotatorFault::NONE && this->guard_.located() &&
          this->guard_.wind_verified() && !this->guard_.blind();
}

void RotatorCore::enter(RotatorState state) {
   this->state_ = state;
   this->modeTime_ = 0.0f;
   this->unwindTime_ = 0.0f;
   this->overWind_ = 0.0f;
   this->startWind_ = this->guard_.wind();
}

void RotatorCore::set_req(float az, float el) {
   if (!std::isfinite(az) || !std::isfinite(el)) return;
   this->reqAz_ = az;
   this->reqEl_ = el;
}

void RotatorCore::set_net(float az, float el) {
   if (!std::isfinite(az) || !std::isfinite(el)) return;
   this->netAz_ = az;
   this->netEl_ = el;
}

bool RotatorCore::request(RotatorState state) {
   if (this->guard_.fault() != RotatorFault::NONE || state == RotatorState::FAULT) return false;
   if (is_automatic(state) && !this->can_track()) return false;
   if (state == RotatorState::RESET_WIND) {
      if (!this->guard_.reset_wind()) return false;
      state = RotatorState::STOPPED;
   }
   this->enter(state);
   return true;
}

void RotatorCore::reset_fault() {
   this->guard_.reset_fault();
   if (this->state_ == RotatorState::FAULT) this->enter(RotatorState::STOPPED);
}

void RotatorCore::suspend() {
   if (this->state_ != RotatorState::FAULT) this->state_ = RotatorState::STOPPED;
   this->last_ = RotatorDrive{};
   this->guard_.unverify_wind();
   this->guard_.reanchor();
}

RotatorDrive RotatorCore::step(float dt, const RotatorSample &s) {
   RotatorDrive out;

   this->guard_.sense(dt, s);
   if (!this->held_) this->guard_.track(dt, this->last_.az, this->last_.el);
   this->held_ = false;
   this->last_ = out;
   this->modeTime_ += dt;

   if (this->guard_.fault() != RotatorFault::NONE) {
      this->state_ = RotatorState::FAULT;
      return out;
   }

   const float az = this->guard_.az();
   const float el = this->guard_.el();
   const float wind = this->guard_.wind();

   // Choose network source
   if (this->state_ == RotatorState::NETWORK) {
      if (!this->netState_) this->enter(RotatorState::STOPPED);
      else {
         this->reqAz_ = this->netAz_;
         this->reqEl_ = this->netEl_;
      }
   }

   // Pointing needs a wind count that can be trusted
   if (is_automatic(this->state_) && !this->can_track()) this->enter(RotatorState::STOPPED);

   // Wait out a short sensor dropout with the motors off
   if (!this->guard_.sensor_ok() && !this->guard_.blind()) {
      this->held_ = true;
      return out;
   }

   // Tracking
   if (this->state_ == RotatorState::NETWORK || this->state_ == RotatorState::MANUAL) {
      this->overWind_ = std::fabs(wind) > this->cfg_.windMax ? this->overWind_ + dt : 0.0f;
      if (this->overWind_ >= this->cfg_.unwindEntryTime && el < 5.0f) this->enter(RotatorState::UNWIND);
      else {
         out.az = this->pointing_speed(this->reqAz_, az);
         out.el = this->pointing_speed(this->reqEl_, el);
      }
   }

   // Park or unwind
   if (this->state_ == RotatorState::PARK || this->state_ == RotatorState::UNWIND) {
      if (wind > 90.0f) out.az = -1.0f;
      else if (wind < -90.0f) out.az = 1.0f;
      else out.az = this->pointing_speed(0.0f, az);

      out.el = this->pointing_speed(this->state_ == RotatorState::PARK ? 45.0f : this->reqEl_, el);

      if (out.az != 0.0f) this->unwindTime_ += dt;
      if (this->unwindTime_ > (std::fabs(this->startWind_) + 180.0f) / this->cfg_.azRateFull ||
          std::fabs(wind) > std::fabs(this->startWind_) + this->cfg_.unwindGrowth) {
         this->guard_.trip(RotatorFault::UNWIND_LIMIT);
         this->state_ = RotatorState::FAULT;
         return RotatorDrive{};
      }

      if (out.az == 0.0f && out.el == 0.0f)
         this->enter(this->state_ == RotatorState::PARK ? RotatorState::STOPPED : RotatorState::NETWORK);
   }

   // Direct controls
   if (this->state_ == RotatorState::RAISE) out.el = 1.0f;
   if (this->state_ == RotatorState::LOWER) out.el = -1.0f;
   if (this->state_ == RotatorState::ROTATE_CW) out.az = 1.0f;
   if (this->state_ == RotatorState::ROTATE_CCW) out.az = -1.0f;

   bool stop = false;

   // Without a wind count to trust, nothing but time limits a jog
   if (!this->guard_.wind_verified() && this->modeTime_ > this->cfg_.unverifiedJogTime) stop = true;

   // Elevation sanity check
   if ((el > 90.0f && out.el > 0.0f) || (el < -5.0f && out.el < 0.0f)) stop = true;

   // Wind sanity check. Skipped when the count may be wrong, as it would then
   // block jogging the cable straight.
   if (this->guard_.wind_verified() && std::fabs(wind) > this->cfg_.windMax + 180.0f && wind * out.az > 0.0f) stop = true;

   if (stop) {
      this->enter(RotatorState::STOPPED);
      out = RotatorDrive{};
   }

   this->last_ = out;
   return out;
}

}  // namespace rotator_controller
}  // namespace esphome
