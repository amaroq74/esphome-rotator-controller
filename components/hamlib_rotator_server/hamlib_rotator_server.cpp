
#include "hamlib_rotator_server.h"
#include "../rotator_controller/rotator_controller.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"

#include <cmath>

namespace esphome {
namespace hamlib_rotator_server {

static const char *const TAG = "hamlib_rotator_server";

void HamlibRotatorServer::setup() {

   socklen_t bind_addrlen =
       socket::set_sockaddr_any(reinterpret_cast<struct sockaddr *>(&(this->bind_addr_)), sizeof(this->bind_addr_), this->server_port_);

   this->socket_ = socket::socket_ip(SOCK_STREAM, PF_INET);

   this->socket_->setblocking(false);
   this->socket_->bind(reinterpret_cast<struct sockaddr *>(&(this->bind_addr_)), bind_addrlen);
   this->socket_->listen(8);
   this->client_ = NULL;

   this->netAz_->publish_state(0.0);
   this->netEl_->publish_state(0.0);
   this->state_->publish_state(false);
}

void HamlibRotatorServer::loop() {
   int16_t ret;
   char    buffer[199];
   char    val0[20];
   char    val1[20];
   char    val2[20];
   float   netAz;
   float   netEl;

   std::unique_ptr<esphome::socket::Socket> newClient;

   struct sockaddr_storage client_addr;
   socklen_t client_addrlen = sizeof(client_addr);

   newClient = this->socket_->accept(reinterpret_cast<struct sockaddr *>(&client_addr), &client_addrlen);

   if (newClient) {
      if ( this->client_ ) this->client_->close();
      this->client_ = std::move(newClient);
      this->client_->setblocking(false);
      ESP_LOGD("Rotor Control", "New network client");
   }

   if (this->client_) {

      if ( (ret = this->client_->read(buffer, 198)) > 0 ) {
         buffer[ret] = 0;

         ret = sscanf(buffer, "%19s %19s %19s", val0, val1, val2);

         // Position Set
         if ( ret == 3 && strcmp(val0, "P") == 0 &&
              std::isfinite(netAz = atof(val1)) && std::isfinite(netEl = atof(val2)) ) {

            // Limit AZ Range
            if ( netAz >  180.0 ) netAz = 180.0;
            if ( netAz < -180.0 ) netAz = -180.0;

            // Limit EL Range
            if ( netEl > 85.0 ) netEl = 85.0;
            if ( netEl < 0.0  ) netEl = 0.0;

            this->netAz_->publish_state(netAz);
            this->netEl_->publish_state(netEl);

            // Refused while a fault is latched or the wind count is not verified
            bool accepted = this->rotator_->command_net(netAz, netEl);
            const char *reply = accepted ? RET_SUCCESS : RET_REJECTED;

            this->state_->publish_state(accepted);
            this->client_->write(reply, strlen(reply));
         }

         // Position Get
         else if ( ret == 1 && strcmp(val0, "p") == 0 ) {
            float curAz = this->rotator_->get_curAz();
            float curEl = this->rotator_->get_curEl();
            if ( curEl < 0 ) curEl = 0;
            sprintf(buffer, "%0.6f\n%0.6f\n", curAz, curEl);
            this->client_->write(buffer, strlen(buffer));
         }

         // Stop, park or quit
         else if ( ret == 1 && ( strcmp(val0, "S") == 0 ||
                                 strcmp(val0, "K") == 0 ||
                                 strcmp(val0, "q") == 0 ) ) {

            this->state_->publish_state(false);
            this->rotator_->set_net_state(false);
            this->client_->write(RET_SUCCESS, strlen(RET_SUCCESS));
         }

         // Error
         else this->client_->write(RET_ERROR, strlen(RET_ERROR));
      }
   }
   else if ( this->state_->state ) {
      this->state_->publish_state(false);
      this->rotator_->set_net_state(false);
   }
}

void HamlibRotatorServer::dump_config() {
   ESP_LOGCONFIG(TAG, "Hamlib Rotator Server:");
   ESP_LOGCONFIG(TAG, "  Port: %u", this->server_port_);
   LOG_SENSOR("   ", "Net Az", this->netAz_);
   LOG_SENSOR("   ", "Net El", this->netEl_);
   LOG_BINARY_SENSOR("   ", "State", this->state_);
}

}}
