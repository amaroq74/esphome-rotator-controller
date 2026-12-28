#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/automation.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/socket/socket.h"

#define RET_SUCCESS "RPRT 0\n"
#define RET_ERROR   "RPRT -1\n"
#define RET_REJECTED "RPRT -9\n"

namespace esphome {

namespace rotator_controller { class RotatorController; }

namespace hamlib_rotator_server {

class HamlibRotatorServer : public Component {
   public:

      void set_netAz_sensor(sensor::Sensor *netAz) { this->netAz_ = netAz; }
      void set_netEl_sensor(sensor::Sensor *netEl) { this->netEl_ = netEl; }
      void set_state_sensor(binary_sensor::BinarySensor *state) { this->state_ = state; }
      void set_server_port(uint16_t port) { this->server_port_ = port; }
      void set_rotator(rotator_controller::RotatorController *rotator) { this->rotator_ = rotator; }

      void setup() override;
      void dump_config() override;
      void loop() override;

      float get_setup_priority() const override { return esphome::setup_priority::AFTER_WIFI; }

   protected:

      struct sockaddr_storage bind_addr_;
      uint16_t server_port_;

      sensor::Sensor *netAz_{nullptr};
      sensor::Sensor *netEl_{nullptr};
      binary_sensor::BinarySensor *state_{nullptr};

      std::unique_ptr<esphome::socket::Socket> socket_{nullptr};
      std::unique_ptr<esphome::socket::Socket> client_{nullptr};

      rotator_controller::RotatorController *rotator_{nullptr};
};

}  // namespace hamlib_rotator_server
}  // namespace esphome
