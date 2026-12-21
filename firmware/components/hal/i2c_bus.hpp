#ifndef I2C_BUS_HPP
#define I2C_BUS_HPP

#include <stdint.h>
#include <stddef.h>
#include "bus_status.hpp"

// I2C bus interface
// addr [0:7]
// Call blocks, data stable until return

class I2CBus {
public:
    virtual BusStatus readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t length) = 0;    
    virtual BusStatus writeRegs(uint8_t addr, uint8_t reg, const uint8_t* data, size_t length) = 0;
};

#endif