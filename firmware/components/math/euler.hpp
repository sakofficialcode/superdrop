#ifndef EULER_HPP
#define EULER_HPP

struct Euler {
    float roll, pitch, yaw;
    Euler() : roll(0), pitch(0), yaw(0) {}
    Euler(float roll, float pitch, float yaw) : roll(roll), pitch(pitch), yaw(yaw) {}
};



#endif