#include <gtest/gtest.h>
#include "math/vec3.hpp"

TEST(Vec3Test, CrossProduct) {
    Vec3 a(1, 0, 0);
    Vec3 b(0, 1, 0);
    Vec3 c = a.cross(b);
    EXPECT_FLOAT_EQ(c.x, 0);
    EXPECT_FLOAT_EQ(c.y, 0);
    EXPECT_FLOAT_EQ(c.z, 1);
}

TEST(Vec3Test, DotProduct) {
    Vec3 a(1, 2, 3);
    Vec3 b(4, 5, 6);
    float dot = a.dot(b);
    EXPECT_FLOAT_EQ(dot, 32);
}

TEST(Vec3Test, Norm) {
    Vec3 a(3, 4, 0);
    float norm = a.norm();
    EXPECT_FLOAT_EQ(norm, 5);
}

TEST(Vec3Test, Normalized) {
    Vec3 a(3, 4, 0);
    Vec3 normalized = a.normalized();
    EXPECT_FLOAT_EQ(normalized.x, 3.0f / 5.0f);
    EXPECT_FLOAT_EQ(normalized.y, 4.0f / 5.0f);
    EXPECT_FLOAT_EQ(normalized.z, 0);
}

TEST(Vec3Test, Addition) {
    Vec3 a(1, 2, 3);
    Vec3 b(4, 5, 6);
    Vec3 sum = a + b;
    EXPECT_FLOAT_EQ(sum.x, 5);
    EXPECT_FLOAT_EQ(sum.y, 7);
    EXPECT_FLOAT_EQ(sum.z, 9);
}

TEST(Vec3Test, Subtraction) {
    Vec3 a(4, 5, 6);
    Vec3 b(1, 2, 3);
    Vec3 diff = a - b;
    EXPECT_FLOAT_EQ(diff.x, 3);
    EXPECT_FLOAT_EQ(diff.y, 3);
    EXPECT_FLOAT_EQ(diff.z, 3);
}

TEST(Vec3Test, ScalarMultiplication) {
    Vec3 a(1, 2, 3);
    float scalar = 2;
    Vec3 result = a * scalar;
    EXPECT_FLOAT_EQ(result.x, 2);
    EXPECT_FLOAT_EQ(result.y, 4);
    EXPECT_FLOAT_EQ(result.z, 6);
}

TEST(Vec3Test, ScalarMultiplicationByZero) {
    Vec3 a(1, 2, 3);
    float scalar = 0;
    Vec3 result = a * scalar;
    EXPECT_FLOAT_EQ(result.x, 0);
    EXPECT_FLOAT_EQ(result.y, 0);
    EXPECT_FLOAT_EQ(result.z, 0);
}

TEST(Vec3Test, ScalarMultiplicationFlipped) {
    Vec3 a(1, 2, 3);
    float scalar = 2;
    Vec3 result = scalar * a;
    EXPECT_FLOAT_EQ(result.x, 2);
    EXPECT_FLOAT_EQ(result.y, 4);
    EXPECT_FLOAT_EQ(result.z, 6);
}

TEST(Vec3Test, NormalizedByZero) {
    Vec3 a(0, 0, 0);
    Vec3 normalized = a.normalized();
    EXPECT_FLOAT_EQ(normalized.x, 0);
    EXPECT_FLOAT_EQ(normalized.y, 0);
    EXPECT_FLOAT_EQ(normalized.z, 0);
}