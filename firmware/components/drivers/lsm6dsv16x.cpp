#include "lsm6dsv16x.hpp"
#include "hal/bus_status.hpp"
#include <cstring>

namespace {
    constexpr float GyroScale = 0.070f * 0.017453292f;
    constexpr float AccScale = 0.000488f * 9.80665f;
}


LSM6DSV16X::LSM6DSV16X(SPIDevice& spi, Clock& clock) {
    this->spi = &spi;
    this->clock = &clock;
}

LSM6DSV16X::Status LSM6DSV16X::init() {
    uint8_t id;
    if (readReg(0x0F, &id, 1) != Status::Ok) return Status::BusError;
    if (id != 0x70) return Status::NotFound;

    if (writeReg(0x12, 0x01) != Status::Ok) return Status::BusError;
    uint8_t status = 0;
    for (int i = 0; i < 10; i++){
        if (readReg(0x12, &status, 1) != Status::Ok) return Status::BusError;
        if ((status & 0x01) == 0x00) break;
        clock->delayMs(1);
    }
    if ((status & 0x01) != 0x00) return Status::Timeout;

    struct RegWrite {
        uint8_t reg;
        uint8_t data;
    };

    constexpr RegWrite configRegs[] = {
        {0x03, 0x01},
        {0x12, 0x44},
        {0x62, 0x01},
        {0x15, 0x04},
        {0x17, 0x03},
        {0x13, 0x02},
        {0x0D, 0x02},
        {0x10, 0x18},
        {0x11, 0x18}
    };
    for (auto& r : configRegs){
        if (writeReg(r.reg, r.data) != Status::Ok) return Status::BusError;
    }


    return Status::Ok;
}

LSM6DSV16X::Status LSM6DSV16X::read(ImuData& sample) {
    uint8_t buf[12];
    if (readReg(0x22, buf, sizeof(buf)) != Status::Ok) return Status::BusError;

    int16_t raw[6];
    std::memcpy(&raw, buf, sizeof(raw));

    sample.gyro.x = raw[0] * GyroScale;
    sample.gyro.y = raw[1] * GyroScale;
    sample.gyro.z = raw[2] * GyroScale;
    sample.acc.x  = raw[3] * AccScale;
    sample.acc.y  = raw[4] * AccScale;
    sample.acc.z  = raw[5] * AccScale;

    return Status::Ok;
}

LSM6DSV16X::Status LSM6DSV16X::readReg(uint8_t reg, uint8_t* buf, size_t len) {
    uint8_t m = 0x80 | reg;
    if (this->spi->transfer(&m, 1, buf, len) != BusStatus::Ok) return Status::BusError;
    return Status::Ok;
}  

LSM6DSV16X::Status LSM6DSV16X::writeReg(uint8_t reg, uint8_t data) {
    uint8_t packet[2] = {reg, data};
    if (this->spi->transfer(packet, 2, nullptr, 0) != BusStatus::Ok) return Status::BusError;
    return Status::Ok;
}
