#ifndef SPI_DEVICE_HPP
#define SPI_DEVICE_HPP

#include "bus_status.hpp"
#include <stddef.h>

class SPIDevice {
public:
    virtual BusStatus transfer(const uint8_t* tx, size_t txLen, uint8_t* rx, size_t rxLen) = 0;
};


#endif