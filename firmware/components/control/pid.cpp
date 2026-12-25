#include "pid.hpp"
#include <algorithm>

namespace {
    constexpr float kPi = 3.14159265f;
}

PID::PID(const PIDGains& gains) : gains(gains) {}

float PID::update(float setpoint, float measurement, float dt) {
    if (!initialized) {
        prevMeasurement = measurement;
        initialized = true;
    }
    if (dt <= 0) return 0;
    float error = setpoint - measurement;
    float p = gains.kp * error;

    float i = integral + gains.ki * error * dt;
    i = std::clamp(i, -gains.intLim, gains.intLim);

    float d = -gains.kd * (measurement - prevMeasurement) / dt;
    if (gains.dFltdFreq > 0) {
        float rc = 1.0f / (2.0f * kPi * gains.dFltdFreq);
        float alpha = dt / (rc + dt);
        dFltd += alpha * (d - dFltd);
    } else {
        dFltd = d;
    }

    prevMeasurement = measurement;

    float out = p + i + dFltd;

    float outClamped = std::clamp(out, -gains.outputLim, gains.outputLim);
    if (!((out > outClamped && error > 0) || (out < outClamped && error < 0))) integral = i;
    
    return outClamped;
}

void PID::reset() {
    integral = 0;
    prevMeasurement = 0;
    dFltd = 0;
    initialized = false;
}

