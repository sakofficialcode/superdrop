#include <gtest/gtest.h>
#include "fake_i2c_bus.hpp"

TEST (fake_i2c_test, read_write)
{
    FakeI2CBus bus(0x50);
    uint8_t data = 0x42;
    EXPECT_EQ(bus.writeRegs(0x50, 0x10, &data, 1), BusStatus::Ok);
    uint8_t read_data = 0;
    EXPECT_EQ(bus.readRegs(0x50, 0x10, &read_data, 1), BusStatus::Ok);
    EXPECT_EQ(read_data, 0x42);
}

TEST (fake_i2c_test, write_out_of_bounds)
{
    FakeI2CBus bus(0x50);
    uint8_t data = 0x42;
    EXPECT_EQ(bus.writeRegs(0x50, 0xFF, &data, 2), BusStatus::Error);
}

TEST (fake_i2c_test, read_out_of_bounds)
{
    FakeI2CBus bus(0x50);
    uint8_t read_data = 0;
    EXPECT_EQ(bus.readRegs(0x50, 0xFF, &read_data, 2), BusStatus::Error);
}

TEST (fake_i2c_test, nack)
{
    FakeI2CBus bus(0x50);
    uint8_t data = 0x42;
    EXPECT_EQ(bus.writeRegs(0x51, 0x10, &data, 1), BusStatus::Nack);
    uint8_t read_data = 0;
    EXPECT_EQ(bus.readRegs(0x51, 0x10, &read_data, 1), BusStatus::Nack);
}

TEST (fake_i2c_test, status)
{
    FakeI2CBus bus(0x50);
    bus.status = BusStatus::Error;
    uint8_t data = 0x42;
    EXPECT_EQ(bus.writeRegs(0x50, 0x10, &data, 1), BusStatus::Error);
    EXPECT_EQ(bus.status, BusStatus::Ok);
    EXPECT_EQ(bus.writeRegs(0x50, 0x10, &data, 1), BusStatus::Ok);
    uint8_t read_data = 0;
    EXPECT_EQ(bus.readRegs(0x50, 0x10, &read_data, 1), BusStatus::Ok);
    EXPECT_EQ(read_data, 0x42);
}