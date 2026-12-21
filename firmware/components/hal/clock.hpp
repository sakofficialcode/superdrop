#ifndef CLOCK_HPP
#define CLOCK_HPP

#include <stdint.h>

class Clock {
public:
    virtual void delayMs(uint32_t ms) = 0;
};


#endif
