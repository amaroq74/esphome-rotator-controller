// rotator_core.h - Pointing loop, cable wind tracking and motion protection.
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Plain C++ with no ESPHome or Arduino dependency, so it can be tested on a PC
// (see tests/). The ESPHome component feeds it one sensor sample per tick and
// applies the two motor speeds it returns.
#pragma once

#include <cstdint>
#include <string>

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
   FAULT,
};

// Values are stored in flash: do not renumber.
enum class RotatorFault : uint8_t {
   NONE = 0,
   AZ_SENSOR = 1,     // Azimuth reading implausible for too long
   AZ_STALL = 2,      // Azimuth motor driven, no movement
   EL_STALL = 3,      // Elevation motor driven, no movement
   AZ_WRONG_WAY = 4,  // Azimuth travel far behind what the motor was told to do
   UNWIND_LIMIT = 5,  // Unwind or park ran too long, or made the wind worse
};

const char *fault_to_string(RotatorFault fault);

struct RotatorConfig {
   // Pointing loop
   float errorMin{2.0f};
   float errorMax{45.0f};
   float errorGain{1.0f / 45.0f};
   float minSpeed{0.25f};
   float windMax{800.0f};

   // Sensor validity
   float fieldMin{0.6f};       // Calibrated field strength, about 1.0 when healthy
   float fieldMax{1.5f};
   float maxRate{25.0f};       // deg/s, faster azimuth changes are not real motion
   float holdTime{5.0f};       // s, bad reading for this long is a fault
   float startupTime{15.0f};   // s, same, before the first good reading
   float resumeRange{30.0f};   // deg, a reading must return this close to be trusted
   float resumeTime{0.5f};     // s, of good readings before moving again
   float anchorTime{2.0f};     // s, of good readings to accept a new position

   // Stall: this much travel, within this long at full or low drive
   float azStallTravel{3.0f};
   float azStallFull{8.0f};
   float azStallSlow{16.0f};
   float elStallTravel{0.5f};
   float elStallFull{5.0f};
   float elStallSlow{20.0f};
   float elMaxRate{10.0f};     // deg/s, faster elevation changes do not count as travel

   // Drive budget: travel to expect at least, and how far behind is a fault
   float azRateFull{4.0f};
   float azRateSlow{0.8f};
   float azBudget{150.0f};

   // Unwind
   float unwindEntryTime{2.0f};
   float unwindGrowth{45.0f};

   // Longest jog while the wind count is not verified
   float unverifiedJogTime{70.0f};

   // Identifies where the azimuth comes from: 0 is the magnetometer
   uint16_t azKey{0};
};

struct RotatorSample {
   bool valid{false};   // The sensor is answering
   float az{0.0f};      // Filtered, -180 to 180
   float el{0.0f};      // Filtered
   float field{1.0f};   // Unfiltered calibrated magnetic field strength
};

struct RotatorDrive {
   float az{0.0f};      // -1.0 to 1.0
   float el{0.0f};
};

// Survives a restart.
struct RotatorSaved {
   uint32_t version;
   float wind;
   float faultAz;
   float faultWind;
   uint8_t fault;
   uint8_t windVerified;
   uint16_t azKey;      // Was unused and always 0, so older saved data still loads
};
static constexpr uint32_t ROTATOR_SAVED_VERSION = 1;

// Decides whether the azimuth can be believed and whether the motors do what
// they are told. Owns the wind count and the latched fault.
class RotatorGuard {
   public:
      explicit RotatorGuard(const RotatorConfig &cfg) : cfg_(cfg) {}

      // New sample. dt is the time since the previous one, in seconds.
      void sense(float dt, const RotatorSample &s);

      // Check the motion against the speeds applied since the previous sample.
      void track(float dt, float spdAz, float spdEl);

      void trip(RotatorFault fault);
      void reset_fault();
      bool reset_wind();
      void unverify_wind() { this->windVerified_ = false; }
      void restore(const RotatorSaved &saved);
      RotatorSaved snapshot() const;

      // Forget the position; the next steady reading becomes the new one.
      void reanchor();

      RotatorFault fault() const { return this->fault_; }
      bool sensor_ok() const { return this->ok_; }
      // The azimuth is unusable and the operator knows: jogging is allowed.
      bool blind() const { return !this->ok_ && this->acked_; }
      bool located() const { return this->everOk_; }
      bool wind_verified() const { return this->windVerified_; }
      float az() const { return this->az_; }
      float el() const { return this->el_; }
      float wind() const { return this->wind_; }
      float fault_az() const { return this->faultAz_; }
      float fault_wind() const { return this->faultWind_; }

   protected:
      struct Stall {
         int dir{0};
         float travel{0.0f};
         float base{0.0f};
         float used{0.0f};
         bool update(float dt, float spd, float delta, float need, float full, float slow);
      };

      const RotatorConfig cfg_;

      float az_{0.0f};         // Last trusted azimuth
      float el_{0.0f};
      float wind_{0.0f};
      float deltaAz_{0.0f};    // Trusted movement in the last sample
      float deltaEl_{0.0f};

      float rawAz_{0.0f};      // Last azimuth, trusted or not
      bool haveRaw_{false};
      bool haveEl_{false};
      bool ok_{false};
      bool everOk_{false};
      bool acked_{false};      // The operator reset the fault with the reading still bad
      int badField_{0};        // Consecutive samples with the field out of range
      float badTime_{0.0f};
      float goodTime_{0.0f};

      bool windVerified_{false};
      Stall stallAz_;
      Stall stallEl_;
      float behind_{0.0f};

      RotatorFault fault_{RotatorFault::NONE};
      float faultAz_{0.0f};
      float faultWind_{0.0f};
};

class RotatorCore {
   public:
      explicit RotatorCore(const RotatorConfig &cfg) : cfg_(cfg), guard_(cfg_) {}

      // One control tick. Returns the motor speeds to apply now.
      RotatorDrive step(float dt, const RotatorSample &s);

      // Tick without a usable sample (calibration): motors off, position forgotten.
      void suspend();

      // Change mode. Returns false, and changes nothing, if it is not allowed now.
      bool request(RotatorState state);

      void reset_fault();

      // Positions that are not finite are ignored
      void set_req(float az, float el);
      void set_net(float az, float el);
      void set_net_state(bool on) { this->netState_ = on; }

      // True if pointing at a commanded position is allowed.
      bool can_track() const;

      RotatorState state() const { return this->state_; }
      float req_az() const { return this->reqAz_; }
      float req_el() const { return this->reqEl_; }

      RotatorGuard &guard() { return this->guard_; }
      const RotatorGuard &guard() const { return this->guard_; }

   protected:
      float pointing_speed(float req, float cur) const;

      const RotatorConfig cfg_;
      RotatorGuard guard_;

      RotatorState state_{RotatorState::STOPPED};
      RotatorDrive last_;
      bool held_{false};         // Motors paused by a sensor dropout in the last tick
      float netAz_{0.0f};
      float netEl_{0.0f};
      float reqAz_{0.0f};
      float reqEl_{0.0f};
      bool netState_{false};

      void enter(RotatorState state);

      float overWind_{0.0f};     // s, wind has been over the limit
      float modeTime_{0.0f};     // s, in the current mode
      float unwindTime_{0.0f};   // s, azimuth driven in the current unwind or park
      float startWind_{0.0f};    // When the current mode started
};

}  // namespace rotator_controller
}  // namespace esphome
