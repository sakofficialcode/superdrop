#ifndef FAKE_SPI_DEVICE_HPP
#define FAKE_SPI_DEVICE_HPP

#include <vector>
#include <cstring>
#include "hal/spi_device.hpp"

struct Write {
    uint8_t reg;
    uint8_t data;
    bool operator==(const Write& other) const {
        return reg == other.reg && data == other.data;
    }
};
    
class FakeSPIDevice : public SPIDevice {
public:
    uint8_t regs[128] = {0};
    std::vector<Write> writes;
    uint8_t selfClearing[128] = {0};
    BusStatus status = BusStatus::Ok;

    BusStatus transfer(const uint8_t* tx, size_t txLen, uint8_t* rx, size_t rxLen) override {
        if (status != BusStatus::Ok){
            BusStatus s = status;
            status = BusStatus::Ok;
            return s;
        }
        if (txLen > 0) {
            bool isRead = tx[0] & 0x80;
            uint8_t reg = tx[0] & 0x7F;
            if (isRead) {
                if (rxLen > 0 && txLen == 1) {
                    if (static_cast<size_t>(reg) + rxLen > 128) return BusStatus::Error;
                    memcpy(rx, &regs[reg], rxLen);
                } else return BusStatus::Error;
            } else {
                if (txLen > 1 && rxLen == 0) {
                    const uint8_t* data = tx + 1;
                    size_t dataLen = txLen - 1;
                    if (static_cast<size_t>(reg) + dataLen > 128) return BusStatus::Error;
                    for (size_t i = 0; i < dataLen; ++i) {
                        regs[reg + i] = data[i];
                        writes.push_back({static_cast<uint8_t>(reg + i), data[i]});
                        regs[reg + i] &= ~selfClearing[reg + i];
                    }
                } else return BusStatus::Error;
            }
        }
        return BusStatus::Ok;
    }
};

#endif