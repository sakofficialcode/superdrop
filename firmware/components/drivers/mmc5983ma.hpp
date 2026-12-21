#ifndef MMC5983MA_HPP
#define MMC5983MA_HPP

#include "hal/i2c_bus.hpp"
#include "hal/clock.hpp"
#include <stdint.h>
#include "math/vec3.hpp"

struct measurement {
    Vec3 mag;
};

class MMC5983MA {
public:
    enum class Status {
        Ok,
        NotFound,
        BusError,
        NotReady
    };

    MMC5983MA (I2CBus& bus, Clock& clock){
        this->bus = &bus;
        this->clock = &clock;
    }
    Status init();
    Status startMeasurement();
    Status readMeasurement(measurement& m);
private:
    I2CBus* bus;
    Clock* clock;
};


#endif