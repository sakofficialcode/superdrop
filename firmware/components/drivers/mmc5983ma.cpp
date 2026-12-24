#include "mmc5983ma.hpp"

namespace {

    constexpr uint8_t kAddr = 0x30;
    constexpr uint8_t kProdID = 0x30;

    constexpr float kScale = 16384.0f;
    constexpr int32_t kOffset = 131072;

    namespace reg {
        constexpr uint8_t Xout0 = 0x00;
        constexpr uint8_t Xout1 = 0x01;
        constexpr uint8_t Yout0 = 0x02;
        constexpr uint8_t Yout1 = 0x03;
        constexpr uint8_t Zout0 = 0x04;
        constexpr uint8_t Zout1 = 0x05;
        constexpr uint8_t XYZout2 = 0x06;
        constexpr uint8_t Tout = 0x07;
        constexpr uint8_t Status = 0x08;
        constexpr uint8_t rCtrl0 = 0x09;
        constexpr uint8_t rCtrl1 = 0x0A;
        constexpr uint8_t rProdID = 0x2F;
    }

    namespace ctrl0 {
        constexpr uint8_t kSet = 1u << 3;
        constexpr uint8_t kTmM = 1u;
    }

    namespace ctrl1 {
        constexpr uint8_t kBwMask = 0x03;
        constexpr uint8_t kSwRst  = 1u << 7;
    }
}

MMC5983MA::Status MMC5983MA::init(){
    uint8_t id = 0;
    if (bus->readRegs(kAddr, reg::rProdID, &id, 1) != BusStatus::Ok || id != kProdID) {
        return Status::NotFound;
    }
    if (bus->writeRegs(kAddr, reg::rCtrl1, &ctrl1::kSwRst, 1) != BusStatus::Ok) {
        return Status::BusError;
    }
    this->clock->delayMs(10);
    if (bus->writeRegs(kAddr, reg::rCtrl0, &ctrl0::kSet, 1) != BusStatus::Ok) {
        return Status::BusError;
    }
    return Status::Ok;
}

MMC5983MA::Status MMC5983MA::startMeasurement(){
    if (bus->writeRegs(kAddr, reg::rCtrl0, &ctrl0::kTmM, 1) != BusStatus::Ok){
        return Status::BusError;
    }
    return MMC5983MA::Status::Ok;
}

MMC5983MA::Status MMC5983MA::readMeasurement(measurement& m){
    uint8_t status = 0;
    uint8_t buf[7];
    uint32_t x, y, z;

    if (bus->readRegs(kAddr, reg::Status, &status, 1) != BusStatus::Ok)
        return Status::BusError;
    if ((status & 0x01) == 0) {
        return Status::NotReady;
    }
    if (bus->readRegs(kAddr, reg::Xout0, buf, 7) != BusStatus::Ok)
        return Status::BusError;
    x = (static_cast<uint32_t>(buf[0]) << 8) | buf[1];
    y = (static_cast<uint32_t>(buf[2]) << 8) | buf[3];
    z = (static_cast<uint32_t>(buf[4]) << 8) | buf[5];
    x = (x << 2) | ((static_cast<uint32_t>(buf[6]) >> 6) & 0x03);
    y = (y << 2) | ((static_cast<uint32_t>(buf[6]) >> 4) & 0x03);
    z = (z << 2) | ((static_cast<uint32_t>(buf[6]) >> 2) & 0x03);

    m.mag.x = (static_cast<int32_t>(x) - kOffset) / kScale;
    m.mag.y = (static_cast<int32_t>(y) - kOffset) / kScale;
    m.mag.z = (static_cast<int32_t>(z) - kOffset) / kScale;

    return MMC5983MA::Status::Ok;
}