#pragma once
#include <stdint.h>

namespace fc {

struct Vec3 {
    float x, y, z;
    Vec3() : x(0.0f), y(0.0f), z(0.0f) {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
};
//convert the code to use operator overloading for vector addition, subtraction, scalar multiplication, dot product, and cross product.
inline Vec3 operator+(const Vec3& a, const Vec3& b) {
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

inline Vec3 operator-(const Vec3& a, const Vec3& b) {
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}

inline Vec3 operator-(const Vec3& a) {
    return Vec3(-a.x, -a.y, -a.z);
}

inline Vec3 operator*(const Vec3& a, float s) {
    return Vec3(a.x * s, a.y * s, a.z * s);
}

inline Vec3 operator*(float s, const Vec3& a) {
    return a * s;
}

inline float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
}

struct Quat {
    float w, x, y, z;

    Quat() : w(1.0f), x(0.0f), y(0.0f), z(0.0f) {}
    Quat(float w_, float x_, float y_, float z_)
        : w(w_), x(x_), y(y_), z(z_) {}
};

struct Mat3 {
    float m[3][3];

    Mat3() {
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                m[r][c] = (r == c) ? 1.0f : 0.0f;
            }
        }
    }
};

struct SensorSample {
    uint32_t t_us;      // timestamp from micros()
    Vec3     f_b_high;  // ADXL375 specific force, body frame, m/s^2
    Vec3     f_b_low;   // BNO055 accelerometer, body frame, m/s^2
    Vec3     w_b;       // BNO055 gyro, body frame, rad/s
    Quat     q;         // BNO055 orientation quaternion
    float    h_baro;    // BME280 barometric altitude, m
    bool     baro_new;   // true if barometric altitude is new since last sample

    SensorSample() : t_us(0), f_b_high(), f_b_low(), w_b(), q(),
                    h_baro(0.0f), baro_new(false) {}
};

} 