#ifndef FAKE_I2C_BUS_HPP
#define FAKE_I2C_BUS_HPP

#include <vector>
#include <cstring>
#include "hal/i2c_bus.hpp"

struct Write {
    uint8_t reg;
    uint8_t data;
    bool operator==(const Write& other) const {
        return reg == other.reg && data == other.data;
    }
};

class FakeI2CBus : public I2CBus {
public:
    explicit FakeI2CBus(uint8_t addr) : addr(addr){}
    uint8_t regs[256] = {0};
    std::vector<Write> writes;
    BusStatus status = BusStatus::Ok;
    BusStatus readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t length) override {
        if (addr != this->addr) return BusStatus::Nack;
        if (status != BusStatus::Ok){
            BusStatus s = status;
            status = BusStatus::Ok;
            return s;
        }
        if (static_cast<size_t>(reg) + length > 256) return BusStatus::Error;
        memcpy(data, &regs[reg], length);
        return BusStatus::Ok;
    }
    BusStatus writeRegs(uint8_t addr, uint8_t reg, const uint8_t* data, size_t length) override {
        if (addr != this->addr) return BusStatus::Nack;
        if (status != BusStatus::Ok){
            BusStatus s = status;
            status = BusStatus::Ok;
            return s;
        }
        if (static_cast<size_t>(reg) + length > 256) return BusStatus::Error;
        for (size_t i = 0; i < length; ++i) {
            regs[reg + i] = data[i];
            writes.push_back({static_cast<uint8_t>(reg + i), data[i]});
        }
        return BusStatus::Ok;
    }
private:
    uint8_t addr;
};

#endif