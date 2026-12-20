// (w, x, y, z)
// +roll -> clockwise facing forward
// +yaw -> clockwise facing down
//Euler yaw -> pitch -> roll

#ifndef QUAT_HPP
#define QUAT_HPP

#include <cmath>
#include <algorithm>
#include "vec3.hpp"
#include "euler.hpp"

struct Quat {
    float w, x, y, z;
    Quat() : w(1), x(0), y(0), z(0) {}
    Quat(float w, float x, float y, float z) : w(w), x(x), y(y), z(z) {}

    Quat operator*(const Quat& other) const {
        return Quat(
            w * other.w - x * other.x - y * other.y - z * other.z,
            w * other.x + x * other.w + y * other.z - z * other.y,
            w * other.y - x * other.z + y * other.w + z * other.x,
            w * other.z + x * other.y - y * other.x + z * other.w
        );
    }

    Quat conjugate() const {
        return Quat(w, -x, -y, -z);
    }

    Quat normalized() const {
        float norm = std::sqrt(w * w + x * x + y * y + z * z);
        if (norm == 0) return Quat(1, 0, 0, 0);
        return Quat(w / norm, x / norm, y / norm, z / norm);
    }

    Vec3 rotate(const Vec3& v) const {
        Quat vecQuat(0, v.x, v.y, v.z);
        Quat res = (*this) * vecQuat * this->conjugate();
        return Vec3(res.x, res.y, res.z);
    }

    Vec3 rotateInverse(const Vec3& v) const {
        Quat vecQuat(0, v.x, v.y, v.z);
        Quat res = this->conjugate() * vecQuat * (*this);
        return Vec3(res.x, res.y, res.z);
    }

    static Quat fromAxisAngle(const Vec3& axis, float angle) {
        if (axis.norm() == 0.0f) return Quat();
        float halfAngle = angle / 2;
        float s = std::sin(halfAngle);
        Vec3 normAxis = axis.normalized();
        return Quat(std::cos(halfAngle), normAxis.x * s, normAxis.y * s, normAxis.z * s);
    }

    Euler toEuler() const {
        float t0 = 2.0f * (w * x + y * z);
        float t1 = 1.0f - 2.0f * (x * x + y * y);
        float roll = std::atan2(t0, t1);

        float t2 = 2.0f * (w * y - z * x);
        t2 = std::clamp(t2, -1.0f, 1.0f);
        float pitch = std::asin(t2);

        float t3 = 2.0f * (w * z + x * y);
        float t4 = 1.0f - 2.0f * (y * y + z * z);
        float yaw = std::atan2(t3, t4);

        return Euler(roll, pitch, yaw);
    }

};


#endif