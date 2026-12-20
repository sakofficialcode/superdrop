#include <gtest/gtest.h>

#include <cmath>

#include "math/euler.hpp"
#include "math/quat.hpp"
#include "math/vec3.hpp"

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kTol = 1e-5f;

float deg(float degrees) { return degrees * kPi / 180.0f; }

// Body axes (forward-right-down) and world axes (north-east-down) as unit vectors.
const Vec3 kForward(1, 0, 0);
const Vec3 kRight(0, 1, 0);
const Vec3 kDown(0, 0, 1);
const Vec3 kNorth(1, 0, 0);
const Vec3 kEast(0, 1, 0);
const Vec3 kUp(0, 0, -1);

void expectVecNear(const Vec3& actual, const Vec3& expected) {
    EXPECT_NEAR(actual.x, expected.x, kTol);
    EXPECT_NEAR(actual.y, expected.y, kTol);
    EXPECT_NEAR(actual.z, expected.z, kTol);
}

// Compares components exactly as written, sign included.
void expectQuatNear(const Quat& actual, const Quat& expected) {
    EXPECT_NEAR(actual.w, expected.w, kTol);
    EXPECT_NEAR(actual.x, expected.x, kTol);
    EXPECT_NEAR(actual.y, expected.y, kTol);
    EXPECT_NEAR(actual.z, expected.z, kTol);
}

// q and -q describe the same rotation, so either sign passes.
void expectSameRotation(const Quat& actual, const Quat& expected) {
    float dot = actual.w * expected.w + actual.x * expected.x +
                actual.y * expected.y + actual.z * expected.z;
    float sign = dot < 0.0f ? -1.0f : 1.0f;
    expectQuatNear(actual, Quat(sign * expected.w, sign * expected.x,
                                sign * expected.y, sign * expected.z));
}

float length(const Quat& q) {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

}  // namespace

TEST(QuatTest, MultiplyFollowsHamiltonRules) {
    const Quat i(0, 1, 0, 0);
    const Quat j(0, 0, 1, 0);
    const Quat k(0, 0, 0, 1);
    expectQuatNear(i * j, k);
    expectQuatNear(j * i, Quat(0, 0, 0, -1));
    expectQuatNear(i * i, Quat(-1, 0, 0, 0));
}

TEST(QuatTest, DefaultIsIdentity) {
    Quat q;
    expectQuatNear(q, Quat(1, 0, 0, 0));
    expectVecNear(q.rotate(Vec3(1, -2, 3)), Vec3(1, -2, 3));
}

TEST(QuatTest, PositiveYawTurnsNorthToEast) {
    Quat q = Quat::fromAxisAngle(kDown, deg(90));
    expectVecNear(q.rotate(kNorth), kEast);
}

TEST(QuatTest, PositivePitchRaisesNose) {
    Quat q = Quat::fromAxisAngle(kRight, deg(90));
    expectVecNear(q.rotate(kForward), kUp);
}

TEST(QuatTest, PositiveRollLowersRightWing) {
    Quat q = Quat::fromAxisAngle(kForward, deg(90));
    expectVecNear(q.rotate(kRight), kDown);
}

TEST(QuatTest, ConjugateUndoesRotation) {
    Quat q = Quat::fromAxisAngle(Vec3(1, 2, 3), deg(40));
    expectQuatNear(q * q.conjugate(), Quat(1, 0, 0, 0));
}

TEST(QuatTest, RotateInverseUndoesRotate) {
    Quat q = Quat::fromAxisAngle(Vec3(1, 2, 3), deg(40));
    Vec3 v(1, -2, 0.5f);
    expectVecNear(q.rotateInverse(q.rotate(v)), v);
}

TEST(QuatTest, RotateInverseExpressesWorldVectorInBody) {
    // Drone yawed 90 degrees faces east, so east is straight ahead in its own frame.
    Quat q = Quat::fromAxisAngle(kDown, deg(90));
    expectVecNear(q.rotateInverse(kEast), kForward);
}

TEST(QuatTest, TwoQuarterRollsMakeHalfRoll) {
    Quat quarter = Quat::fromAxisAngle(kForward, deg(90));
    Quat half = Quat::fromAxisAngle(kForward, deg(180));
    expectSameRotation(quarter * quarter, half);
}

TEST(QuatTest, ProductAppliesRightOperandFirst) {
    Quat a = Quat::fromAxisAngle(kDown, deg(90));
    Quat b = Quat::fromAxisAngle(kRight, deg(30));
    Vec3 v(1, 2, 3);
    expectVecNear((a * b).rotate(v), a.rotate(b.rotate(v)));
}

TEST(QuatTest, FromAxisAngleIsUnitLength) {
    Quat q = Quat::fromAxisAngle(Vec3(1, 2, 3), deg(70));
    EXPECT_NEAR(length(q), 1.0f, kTol);
}

TEST(QuatTest, FromAxisAngleIgnoresAxisLength) {
    expectSameRotation(Quat::fromAxisAngle(Vec3(0, 0, 5), deg(30)),
                       Quat::fromAxisAngle(Vec3(0, 0, 1), deg(30)));
}

TEST(QuatTest, FromAxisAngleWithZeroAxisIsIdentity) {
    expectQuatNear(Quat::fromAxisAngle(Vec3(0, 0, 0), deg(30)), Quat(1, 0, 0, 0));
}

TEST(QuatTest, NormalizedScalesToUnitLength) {
    expectQuatNear(Quat(1, 1, 1, 1).normalized(), Quat(0.5f, 0.5f, 0.5f, 0.5f));
}

TEST(QuatTest, NormalizedZeroIsIdentity) {
    expectQuatNear(Quat(0, 0, 0, 0).normalized(), Quat(1, 0, 0, 0));
}

TEST(QuatTest, ToEulerRecoversYawPitchRoll) {
    const float roll = deg(10);
    const float pitch = deg(-20);
    const float yaw = deg(30);
    // Yaw, then pitch, then roll, each about the drone's own axes.
    Quat q = Quat::fromAxisAngle(kDown, yaw) *
             Quat::fromAxisAngle(kRight, pitch) *
             Quat::fromAxisAngle(kForward, roll);
    Euler e = q.toEuler();
    EXPECT_NEAR(e.roll, roll, kTol);
    EXPECT_NEAR(e.pitch, pitch, kTol);
    EXPECT_NEAR(e.yaw, yaw, kTol);
}

TEST(QuatTest, ToEulerClampsPitchJustPastVertical) {
    // Slightly longer than 1, so the asin input comes out just above 1.
    Quat q(0.7072f, 0.0f, 0.7072f, 0.0f);
    Euler e = q.toEuler();
    EXPECT_FALSE(std::isnan(e.pitch));
    EXPECT_NEAR(e.pitch, kPi / 2, kTol);
}
