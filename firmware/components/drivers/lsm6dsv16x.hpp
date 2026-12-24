#ifndef LSM6DSV16X_HPP
#define LSM6DSV16X_HPP

#include "hal/spi_device.hpp"
#include "hal/clock.hpp"
#include "math/vec3.hpp"

struct ImuData {
    Vec3 gyro;
    Vec3 acc;
};

class LSM6DSV16X {
public:
    enum class Status {
        Ok,
        NotFound,
        BusError,
        Timeout
    };

    LSM6DSV16X(SPIDevice& spi, Clock& clock);
    Status init();
    Status read(ImuData& sample);

private:
    SPIDevice* spi;
    Clock* clock;
    Status readReg(uint8_t reg, uint8_t* buf, size_t len);
    Status writeReg(uint8_t reg, uint8_t data);
};


#endif
