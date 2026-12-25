#include <gtest/gtest.h>
#include <cmath>

#include "control/pid.hpp"

namespace {

constexpr float kDt = 0.002f;  // the 500 Hz flight_control loop
constexpr float kPi = 3.14159265f;

PIDGains makeGains(float kp, float ki, float kd) {
    PIDGains g;
    g.kp = kp;
    g.ki = ki;
    g.kd = kd;
    return g;
}

// ---- P ----

TEST(PIDTest, ProportionalOnly) {
    PID pid(makeGains(2.0f, 0.0f, 0.0f));

    EXPECT_FLOAT_EQ(pid.update(1.0f, 0.5f, kDt), 1.0f);    // error +0.5
    EXPECT_FLOAT_EQ(pid.update(0.0f, 0.5f, kDt), -1.0f);   // error -0.5
}

TEST(PIDTest, DefaultLimitsDoNotClamp) {
    // With no limits set, the output is whatever the gains produce.
    PID pid(makeGains(1000.0f, 0.0f, 0.0f));

    EXPECT_FLOAT_EQ(pid.update(1.0f, 0.0f, kDt), 1000.0f);
}

// ---- I ----

TEST(PIDTest, IntegralAccumulates) {
    PID pid(makeGains(0.0f, 1.0f, 0.0f));

    // Error 1 for 50 steps of 2 ms = 0.1 s, so the I term is ki * 1 * 0.1.
    float out = 0.0f;
    for (int i = 0; i < 50; ++i) {
        out = pid.update(1.0f, 0.0f, kDt);
    }
    EXPECT_NEAR(out, 0.1f, 1e-5f);
}

TEST(PIDTest, IntegralStopsAtIntegralLimit) {
    PIDGains g = makeGains(0.0f, 1.0f, 0.0f);
    g.intLim = 0.05f;
    PID pid(g);

    // Unclamped, this would reach 0.2.
    float out = 0.0f;
    for (int i = 0; i < 100; ++i) {
        out = pid.update(1.0f, 0.0f, kDt);
    }
    EXPECT_FLOAT_EQ(out, 0.05f);
}

// ---- output limit and anti-windup ----

TEST(PIDTest, OutputClampedToOutputLimit) {
    PIDGains g = makeGains(10.0f, 0.0f, 0.0f);
    g.outputLim = 1.0f;
    PID pid(g);

    EXPECT_FLOAT_EQ(pid.update(1.0f, 0.0f, kDt), 1.0f);
    EXPECT_FLOAT_EQ(pid.update(-1.0f, 0.0f, kDt), -1.0f);
}

TEST(PIDTest, AntiWindupLeavesSaturationImmediately) {
    // Pure I controller held at its output limit for 1 s by a large error,
    // as with a stuck motor or a drone sitting tilted on the ground.
    PIDGains g = makeGains(0.0f, 1.0f, 0.0f);
    g.outputLim = 1.0f;
    PID pid(g);

    for (int i = 0; i < 500; ++i) {
        pid.update(10.0f, 0.0f, kDt);
    }

    // Without anti-windup the integral would have reached 10 and the output
    // would stay pinned at 1 for about 9 s after the error reverses. With it,
    // the integral stopped near 1, so the output comes off the limit at once.
    float out = pid.update(-1.0f, 0.0f, kDt);
    EXPECT_LT(out, 1.0f);
    EXPECT_GT(out, 0.9f);
}

TEST(PIDTest, AntiWindupWorksInTheNegativeDirection) {
    PIDGains g = makeGains(0.0f, 1.0f, 0.0f);
    g.outputLim = 1.0f;
    PID pid(g);

    for (int i = 0; i < 500; ++i) {
        pid.update(-10.0f, 0.0f, kDt);
    }

    float out = pid.update(1.0f, 0.0f, kDt);
    EXPECT_GT(out, -1.0f);
    EXPECT_LT(out, -0.9f);
}

// ---- D ----

TEST(PIDTest, NoDerivativeKickOnSetpointStep) {
    // A large D gain, and a setpoint that jumps while the measurement stays put.
    PID pid(makeGains(1.0f, 0.0f, 1.0f));
    pid.update(0.0f, 0.0f, kDt);

    // D comes from the measurement, which didn't move, so only P responds.
    // D on the error would add 1 * 1 / 0.002 = 500 here.
    EXPECT_FLOAT_EQ(pid.update(1.0f, 0.0f, kDt), 1.0f);
}

TEST(PIDTest, DerivativeOpposesRisingMeasurement) {
    // No filter cutoff set, so D is applied unfiltered.
    PID pid(makeGains(0.0f, 0.0f, 0.01f));
    pid.update(0.0f, 0.0f, kDt);

    // The measurement rises 0.002 in 2 ms, a rate of 1 per second.
    // D = -kd * 1 = -0.01: it pushes against the motion.
    EXPECT_NEAR(pid.update(0.0f, 0.002f, kDt), -0.01f, 1e-6f);
}

TEST(PIDTest, FirstUpdateHasNoDerivativeSpike) {
    // Starting at a measurement far from 0, for example powering up tilted.
    // If the previous measurement started at 0, D would be -1 * 100 / 0.002.
    PID pid(makeGains(0.0f, 0.0f, 1.0f));

    EXPECT_FLOAT_EQ(pid.update(0.0f, 100.0f, kDt), 0.0f);
}

TEST(PIDTest, DerivativeFilterSmoothsThenSettles) {
    PIDGains g = makeGains(0.0f, 0.0f, 0.01f);
    g.dFltdFreq = 30.0f;
    PID pid(g);
    pid.update(0.0f, 0.0f, kDt);

    // First-order low-pass: on the first step after a change, the filtered D
    // moves only alpha of the way to the unfiltered value of -0.01.
    float rc = 1.0f / (2.0f * kPi * 30.0f);
    float alpha = kDt / (rc + kDt);  // about 0.27 at 30 Hz and 500 Hz
    float measurement = 0.002f;
    EXPECT_NEAR(pid.update(0.0f, measurement, kDt), alpha * -0.01f, 1e-6f);

    // On a steady ramp of 1 per second, it settles to the true value.
    float out = 0.0f;
    for (int i = 0; i < 200; ++i) {
        measurement += 0.002f;
        out = pid.update(0.0f, measurement, kDt);
    }
    EXPECT_NEAR(out, -0.01f, 1e-5f);
}

// ---- reset and bad input ----

TEST(PIDTest, ResetMakesItBehaveLikeANewController) {
    PIDGains g = makeGains(1.0f, 1.0f, 1.0f);
    PID used(g);
    for (int i = 0; i < 100; ++i) {
        used.update(1.0f, 0.01f * i, kDt);  // builds up integral and D history
    }
    used.reset();

    PID fresh(g);
    EXPECT_FLOAT_EQ(used.update(1.0f, 5.0f, kDt), fresh.update(1.0f, 5.0f, kDt));
    EXPECT_FLOAT_EQ(used.update(1.0f, 5.5f, kDt), fresh.update(1.0f, 5.5f, kDt));
}

TEST(PIDTest, NonPositiveDtReturnsZero) {
    PID pid(makeGains(1.0f, 1.0f, 1.0f));

    EXPECT_FLOAT_EQ(pid.update(1.0f, 0.0f, 0.0f), 0.0f);
    EXPECT_FLOAT_EQ(pid.update(1.0f, 0.0f, -kDt), 0.0f);

    // The bad calls left no inf or NaN behind: the next normal update is
    // P = 1 plus one step of I = 0.002, and D = 0 since the measurement is unchanged.
    float out = pid.update(1.0f, 0.0f, kDt);
    EXPECT_TRUE(std::isfinite(out));
    EXPECT_NEAR(out, 1.002f, 1e-6f);
}

}  // namespace
