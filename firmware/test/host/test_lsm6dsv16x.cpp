#include <gtest/gtest.h>
#include <ostream>
#include <vector>

#include "drivers/lsm6dsv16x.hpp"
#include "fake_clock.hpp"
#include "fake_spi_device.hpp"

// Register addresses and expected values come from the LSM6DSV16X datasheet
// (DS13510 Rev 4), not from the driver, so these tests check the driver
// against the chip rather than against its own constants.

// Lets GoogleTest print a Write as {reg 0x12, data 0x1} when a test fails.
// It has to be in the same namespace as Write for GoogleTest to find it.
static void PrintTo(const Write& w, std::ostream* os) {
    *os << std::hex << "{reg 0x" << int(w.reg) << ", data 0x" << int(w.data) << "}" << std::dec;
}

namespace {

constexpr float kPi = 3.14159265f;

// One count in SI units, from Table 3 (p. 12): 70 mdps per count at
// +-2000 dps and 0.488 mg per count at +-16 g.
constexpr float kGyroLsb = 0.070f * kPi / 180.0f;   // rad/s
constexpr float kAccLsb = 0.000488f * 9.80665f;     // m/s^2

class LSM6DSV16XTest : public ::testing::Test {
protected:
    FakeSPIDevice spi;
    FakeClock clock;
    LSM6DSV16X imu{spi, clock};

    // A chip that answers WHO_AM_I and finishes its software reset at once.
    void makeChipPresent() {
        spi.regs[0x0F] = 0x70;          // WHO_AM_I
        spi.selfClearing[0x12] = 0x01;  // CTRL3 bit 0, SW_RESET, clears itself
    }

    // Puts one sample in the output registers 0x22-0x2D, in datasheet order:
    // gyro X, Y, Z then accel X, Y, Z, each as low byte then high byte.
    void loadSample(const uint8_t (&data)[12]) {
        for (size_t i = 0; i < 12; ++i) {
            spi.regs[0x22 + i] = data[i];
        }
    }
};

// ---- init ----

TEST_F(LSM6DSV16XTest, InitSucceedsWithFullSequence) {
    makeChipPresent();

    EXPECT_EQ(imu.init(), LSM6DSV16X::Status::Ok);

    std::vector<Write> expected{
        {0x12, 0x01},  // CTRL3: SW_RESET
        {0x03, 0x01},  // IF_CFG: I2C_I3C_disable
        {0x12, 0x44},  // CTRL3: BDU + IF_INC
        {0x62, 0x01},  // HAODR_CFG: HAODR_SEL = 01, while both sensors are still off
        {0x15, 0x04},  // CTRL6: gyro +-2000 dps
        {0x17, 0x03},  // CTRL8: accel +-16 g
        {0x13, 0x02},  // CTRL4: DRDY_PULSED
        {0x0D, 0x02},  // INT1_CTRL: INT1_DRDY_G
        {0x10, 0x18},  // CTRL1: accel on, high-accuracy ODR mode, 500 Hz
        {0x11, 0x18},  // CTRL2: gyro on, high-accuracy ODR mode, 500 Hz
    };
    EXPECT_EQ(spi.writes, expected);
}

TEST_F(LSM6DSV16XTest, InitWrongIdIsNotFound) {
    // WHO_AM_I left at 0x00, which is also what a bus with no chip on it can read as.
    EXPECT_EQ(imu.init(), LSM6DSV16X::Status::NotFound);
    EXPECT_TRUE(spi.writes.empty());
}

TEST_F(LSM6DSV16XTest, InitResetThatNeverFinishesIsTimeout) {
    // No selfClearing, so SW_RESET stays set like a chip stuck in reset.
    spi.regs[0x0F] = 0x70;

    EXPECT_EQ(imu.init(), LSM6DSV16X::Status::Timeout);

    // It waited before giving up, and configured nothing after the reset.
    EXPECT_GT(clock.totalMs, 0u);
    std::vector<Write> expected{{0x12, 0x01}};
    EXPECT_EQ(spi.writes, expected);
}

TEST_F(LSM6DSV16XTest, InitBusFailureIsBusError) {
    makeChipPresent();
    spi.status = BusStatus::Error;  // fails the first transfer, the WHO_AM_I read

    EXPECT_EQ(imu.init(), LSM6DSV16X::Status::BusError);
    EXPECT_TRUE(spi.writes.empty());
}

// ---- read: decoding ----

TEST_F(LSM6DSV16XTest, ReadAxesInDatasheetOrder) {
    // A different count on each axis catches a wrong start register, swapped
    // axes or swapped bytes (0x0001 read the wrong way round would be 256).
    loadSample({0x01, 0x00, 0x02, 0x00, 0x03, 0x00,    // gyro X, Y, Z = 1, 2, 3
                0x04, 0x00, 0x05, 0x00, 0x06, 0x00});  // accel X, Y, Z = 4, 5, 6
    ImuData s;

    ASSERT_EQ(imu.read(s), LSM6DSV16X::Status::Ok);

    EXPECT_FLOAT_EQ(s.gyro.x, 1 * kGyroLsb);
    EXPECT_FLOAT_EQ(s.gyro.y, 2 * kGyroLsb);
    EXPECT_FLOAT_EQ(s.gyro.z, 3 * kGyroLsb);
    EXPECT_FLOAT_EQ(s.acc.x, 4 * kAccLsb);
    EXPECT_FLOAT_EQ(s.acc.y, 5 * kAccLsb);
    EXPECT_FLOAT_EQ(s.acc.z, 6 * kAccLsb);
}

TEST_F(LSM6DSV16XTest, ReadTwosComplement) {
    // 0xFFFF = -1, 0x8000 = -32768 (most negative), 0x7FFF = +32767 (most positive).
    loadSample({0xFF, 0xFF, 0x00, 0x80, 0xFF, 0x7F,    // gyro
                0xFF, 0xFF, 0x00, 0x80, 0xFF, 0x7F});  // accel
    ImuData s;

    ASSERT_EQ(imu.read(s), LSM6DSV16X::Status::Ok);

    EXPECT_FLOAT_EQ(s.gyro.x, -1 * kGyroLsb);
    EXPECT_FLOAT_EQ(s.gyro.y, -32768 * kGyroLsb);
    EXPECT_FLOAT_EQ(s.gyro.z, 32767 * kGyroLsb);
    EXPECT_FLOAT_EQ(s.acc.x, -1 * kAccLsb);
    EXPECT_FLOAT_EQ(s.acc.y, -32768 * kAccLsb);
    EXPECT_FLOAT_EQ(s.acc.z, 32767 * kAccLsb);
}

TEST_F(LSM6DSV16XTest, ReadScaleGivesPhysicalUnits) {
    // Gyro X: 1000 counts = 70 dps. Accel Z: 2049 counts = about 1 g, what a
    // chip lying flat reads. 2049 = 0x0801, sent as 0x01, 0x08.
    loadSample({0xE8, 0x03, 0x00, 0x00, 0x00, 0x00,    // gyro X = 1000
                0x00, 0x00, 0x00, 0x00, 0x01, 0x08});  // accel Z = 2049
    ImuData s;

    ASSERT_EQ(imu.read(s), LSM6DSV16X::Status::Ok);

    EXPECT_NEAR(s.gyro.x, 70.0f * kPi / 180.0f, 1e-5f);  // 1.2217 rad/s
    EXPECT_NEAR(s.acc.z, 9.80665f, 0.01f);
}

// ---- read: errors ----

TEST_F(LSM6DSV16XTest, ReadBusFailureIsBusError) {
    loadSample({0x01, 0x00, 0x02, 0x00, 0x03, 0x00,
                0x04, 0x00, 0x05, 0x00, 0x06, 0x00});
    spi.status = BusStatus::Error;
    ImuData s;
    s.gyro = Vec3(1.0f, 2.0f, 3.0f);
    s.acc = Vec3(4.0f, 5.0f, 6.0f);

    EXPECT_EQ(imu.read(s), LSM6DSV16X::Status::BusError);

    // The caller's previous sample is left alone.
    EXPECT_FLOAT_EQ(s.gyro.x, 1.0f);
    EXPECT_FLOAT_EQ(s.gyro.y, 2.0f);
    EXPECT_FLOAT_EQ(s.gyro.z, 3.0f);
    EXPECT_FLOAT_EQ(s.acc.x, 4.0f);
    EXPECT_FLOAT_EQ(s.acc.y, 5.0f);
    EXPECT_FLOAT_EQ(s.acc.z, 6.0f);
}

}  // namespace
