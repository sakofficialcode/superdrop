#ifndef FAKE_CLOCK_HPP
#define FAKE_CLOCK_HPP

#include "hal/clock.hpp"

class FakeClock : public Clock {
public:
    uint32_t totalMs = 0;
    void delayMs(uint32_t ms) override {
        totalMs += ms;
    }
};

#endif