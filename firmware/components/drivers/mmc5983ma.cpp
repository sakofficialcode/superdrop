#include "mmc5983ma.hpp"

namespace {

    constexpr uint8_t kAddr = 0x30;
    constexpr uint8_t kProdID = 0x30;

    namespace reg {
        constexpr uint8_t rXU = 0x00;
        constexpr uint8_t rXM = 0x01;
        constexpr uint8_t rYU = 0x02;
        constexpr uint8_t rYM = 0x03;
        constexpr uint8_t rZU = 0x04;
        constexpr uint8_t rZM = 0x05;
        constexpr uint8_t rXYZL = 0x06;
        constexpr uint8_t rStatus = 0x08;
        constexpr uint8_t rCtrl0 = 0x09;
        constexpr uint8_t rCtrl1 = 0x0A;
        constexpr uint8_t rProdID = 0x2F;
    }

    namespace ctrl0 {
        constexpr uint8_t kSet = 1u << 3;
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
    // Implementation here
    return MMC5983MA::Status::Ok;
}

MMC5983MA::Status MMC5983MA::readMeasurement(measurement& m){
    // Implementation here
    return MMC5983MA::Status::Ok;
}