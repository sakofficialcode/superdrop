#ifndef BUS_STATUS_HPP
#define BUS_STATUS_HPP

#include <stdint.h>

enum class BusStatus : uint8_t {
    Ok      = 0,
    Nack    = 1,
    Timeout = 2,
    Error   = 3,
    BusOff = 4,
    Unknown = 5
};

#endif