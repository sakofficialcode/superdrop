#include <gtest/gtest.h>
#include <ostream>
#include <vector>

#include "drivers/mmc5983ma.hpp"
#include "fake_clock.hpp"
#include "fake_i2c_bus.hpp"

// Register addresses and expected values come from the MMC5983MA datasheet
// (Rev A), not from the driver, so these tests check the driver against the
// chip rather than against its own constants.

// Lets GoogleTest print a Write as {reg 0x0A, data 0x80} when a test fails.
// It has to be in the same namespace as Write for GoogleTest to find it.
static void PrintTo(const Write& w, std::ostream* os) {
    *os << std::hex << "{reg 0x" << int(w.reg) << ", data 0x" << int(w.data) << "}" << std::dec;
}

namespace {

constexpr uint8_t kAddr = 0x30;

// One count of the 18-bit output, in gauss (16384 counts per gauss).
constexpr float kLsb = 1.0f / 16384.0f;

class MMC5983MATest : public ::testing::Test {
protected:
    FakeI2CBus bus{kAddr};
    FakeClock clock;
    MMC5983MA mag{bus, clock};

    // Puts a finished measurement in the fake: data registers 0x00-0x06 in
    // datasheet order (X high, X mid, Y high, Y mid, Z high, Z mid, low bits),
    // and Meas_M_Done set in the status register.
    void loadMeasurement(const uint8_t (&data)[7]) {
        for (size_t i = 0; i < 7; ++i) {
            bus.regs[i] = data[i];
        }
        bus.regs[0x08] = 0x01;
    }
};

// ---- init ----

TEST_F(MMC5983MATest, InitSucceeds) {
    bus.regs[0x2F] = 0x30;  // product ID

    EXPECT_EQ(mag.init(), MMC5983MA::Status::Ok);

    // SW_RST (bit 7) to Ctrl1, then SET (bit 3) to Ctrl0.
    std::vector<Write> expected{{0x0A, 0x80}, {0x09, 0x08}};
    EXPECT_EQ(bus.writes, expected);
    // The datasheet asks for 10 ms after a software reset.
    EXPECT_GE(clock.totalMs, 10u);
}

TEST_F(MMC5983MATest, InitWrongIdIsNotFound) {
    bus.regs[0x2F] = 0x12;  // some other chip answering at 0x30

    EXPECT_EQ(mag.init(), MMC5983MA::Status::NotFound);
    EXPECT_TRUE(bus.writes.empty());
}

TEST_F(MMC5983MATest, InitNoDeviceIsNotFound) {
    FakeI2CBus emptyBus(0x31);  // nothing at 0x30, so every transfer is NACKed
    MMC5983MA absent(emptyBus, clock);

    EXPECT_EQ(absent.init(), MMC5983MA::Status::NotFound);
    EXPECT_TRUE(emptyBus.writes.empty());
}

// ---- startMeasurement ----

TEST_F(MMC5983MATest, StartMeasurementWritesTmM) {
    EXPECT_EQ(mag.startMeasurement(), MMC5983MA::Status::Ok);

    // TM_M is bit 0 of Ctrl0.
    std::vector<Write> expected{{0x09, 0x01}};
    EXPECT_EQ(bus.writes, expected);
}

TEST_F(MMC5983MATest, StartMeasurementBusFailureIsBusError) {
    bus.status = BusStatus::Nack;

    EXPECT_EQ(mag.startMeasurement(), MMC5983MA::Status::BusError);
}

// ---- readMeasurement: errors ----

TEST_F(MMC5983MATest, ReadBeforeMeasurementDoneIsNotReady) {
    loadMeasurement({0x90, 0x00, 0x90, 0x00, 0x90, 0x00, 0x00});
    bus.regs[0x08] = 0x00;  // Meas_M_Done clear
    measurement m;
    m.mag = Vec3(1.0f, 2.0f, 3.0f);

    EXPECT_EQ(mag.readMeasurement(m), MMC5983MA::Status::NotReady);

    // The caller's previous value is left alone.
    EXPECT_FLOAT_EQ(m.mag.x, 1.0f);
    EXPECT_FLOAT_EQ(m.mag.y, 2.0f);
    EXPECT_FLOAT_EQ(m.mag.z, 3.0f);
}

TEST_F(MMC5983MATest, ReadBusFailureIsBusError) {
    loadMeasurement({0x90, 0x00, 0x90, 0x00, 0x90, 0x00, 0x00});
    bus.status = BusStatus::Nack;
    measurement m;
    m.mag = Vec3(1.0f, 2.0f, 3.0f);

    EXPECT_EQ(mag.readMeasurement(m), MMC5983MA::Status::BusError);

    EXPECT_FLOAT_EQ(m.mag.x, 1.0f);
    EXPECT_FLOAT_EQ(m.mag.y, 2.0f);
    EXPECT_FLOAT_EQ(m.mag.z, 3.0f);
}

// ---- readMeasurement: decoding ----
// Raw output is 18-bit unsigned with zero field at 131072 (0x20000).
// High byte = raw bits 17:10, mid byte = bits 9:2, and register 0x06 holds
// bits 1:0 for X (7:6), Y (5:4) and Z (3:2).

TEST_F(MMC5983MATest, ZeroFieldReadsZero) {
    // 0x20000 >> 10 = 0x80, everything below it is 0.
    loadMeasurement({0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x00});
    measurement m;

    ASSERT_EQ(mag.readMeasurement(m), MMC5983MA::Status::Ok);

    EXPECT_FLOAT_EQ(m.mag.x, 0.0f);
    EXPECT_FLOAT_EQ(m.mag.y, 0.0f);
    EXPECT_FLOAT_EQ(m.mag.z, 0.0f);
}

TEST_F(MMC5983MATest, PlusAndMinusOneGauss) {
    // +1 G = 131072 + 16384 = 0x24000, high byte 0x90.
    // -1 G = 131072 - 16384 = 0x1C000, high byte 0x70.
    loadMeasurement({0x90, 0x00, 0x70, 0x00, 0x80, 0x00, 0x00});
    measurement m;

    ASSERT_EQ(mag.readMeasurement(m), MMC5983MA::Status::Ok);

    EXPECT_FLOAT_EQ(m.mag.x, 1.0f);
    EXPECT_FLOAT_EQ(m.mag.y, -1.0f);
    EXPECT_FLOAT_EQ(m.mag.z, 0.0f);
}

TEST_F(MMC5983MATest, MidByteIsBits9To2) {
    // A mid byte of n adds n * 4 counts.
    loadMeasurement({0x80, 0x01, 0x80, 0x10, 0x80, 0xFF, 0x00});
    measurement m;

    ASSERT_EQ(mag.readMeasurement(m), MMC5983MA::Status::Ok);

    EXPECT_FLOAT_EQ(m.mag.x, 4 * kLsb);
    EXPECT_FLOAT_EQ(m.mag.y, 64 * kLsb);
    EXPECT_FLOAT_EQ(m.mag.z, 1020 * kLsb);
}

TEST_F(MMC5983MATest, LowBitsComeFromRegister6) {
    // 0xE4 = 11 10 01 00: X = 3, Y = 2, Z = 1, reserved bits 0.
    loadMeasurement({0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0xE4});
    measurement m;

    ASSERT_EQ(mag.readMeasurement(m), MMC5983MA::Status::Ok);

    EXPECT_FLOAT_EQ(m.mag.x, 3 * kLsb);
    EXPECT_FLOAT_EQ(m.mag.y, 2 * kLsb);
    EXPECT_FLOAT_EQ(m.mag.z, 1 * kLsb);
}

TEST_F(MMC5983MATest, ReservedBitsInRegister6AreIgnored) {
    // Bits 1:0 of register 0x06 are reserved and must not reach any axis.
    loadMeasurement({0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x03});
    measurement m;

    ASSERT_EQ(mag.readMeasurement(m), MMC5983MA::Status::Ok);

    EXPECT_FLOAT_EQ(m.mag.x, 0.0f);
    EXPECT_FLOAT_EQ(m.mag.y, 0.0f);
    EXPECT_FLOAT_EQ(m.mag.z, 0.0f);
}

TEST_F(MMC5983MATest, MinimumReadsMinusEightGauss) {
    // Raw 0 is -131072 counts. This fails if the offset is subtracted
    // before the value is made signed.
    loadMeasurement({0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    measurement m;

    ASSERT_EQ(mag.readMeasurement(m), MMC5983MA::Status::Ok);

    EXPECT_FLOAT_EQ(m.mag.x, -8.0f);
    EXPECT_FLOAT_EQ(m.mag.y, -8.0f);
    EXPECT_FLOAT_EQ(m.mag.z, -8.0f);
}

TEST_F(MMC5983MATest, MaximumReadsJustUnderEightGauss) {
    // Raw 0x3FFFF = 262143 is +131071 counts.
    loadMeasurement({0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC});
    measurement m;

    ASSERT_EQ(mag.readMeasurement(m), MMC5983MA::Status::Ok);

    EXPECT_FLOAT_EQ(m.mag.x, 131071 * kLsb);
    EXPECT_FLOAT_EQ(m.mag.y, 131071 * kLsb);
    EXPECT_FLOAT_EQ(m.mag.z, 131071 * kLsb);
}

}  // namespace
