#ifndef PID_HPP
#define PID_HPP

#include <limits>

struct PIDGains {
    float kp = 0;
    float ki = 0;
    float kd = 0;

    float intLim = std::numeric_limits<float>::infinity();
    float outputLim = std::numeric_limits<float>::infinity();
    float dFltdFreq = 0;
};

class PID {
public:
    PID(const PIDGains& gains);
    float update(float setpoint, float measurement, float dt);
    void reset();
private:
    PIDGains gains;
    float integral = 0;
    float prevMeasurement = 0;
    float dFltd = 0;
    bool initialized = false;
};

#endif