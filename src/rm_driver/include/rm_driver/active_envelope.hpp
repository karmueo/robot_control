// Current (unnamed) flange envelope from the controller's JSON protocol.
#pragma once
#include "rm_define.h"
#include <string>

namespace rm_driver {
struct ActiveEnvelope {
    std::string address;
    int port;
    rm_envelope_balls_list_t read() const;
    void install(const rm_envelope_balls_list_t &balls) const;
};
}
