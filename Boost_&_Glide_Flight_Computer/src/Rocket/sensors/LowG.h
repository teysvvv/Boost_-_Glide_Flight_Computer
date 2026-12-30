#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

enum class LowGError {
  NO_ERROR,
  CANNOT_CONNECT_BNO055,
};

struct LowGData {
  float ax, ay, az;      // g
  float gx, gy, gz;      // deg/s
  float mx, my, mz;      // uT
  uint32_t timestamp_us;
};

struct LowGVec {         // just 3 numbers, so a getter can return them together
  float x, y, z;
};

struct LowGQuaternion {
  float qw, qx, qy, qz; // quaternion components
};
struct LowGOrientation {
  float roll, pitch, yaw; // degrees
};
constexpr uint8_t BNO055_I2C_ADDR = 0x29;

class LowG {
public:
    LowGError init();
    void update();
    LowGVec getAcceleration() const { return {ax, ay, az}; }
    LowGVec getGyroscope() const { return {gx, gy, gz}; }
    LowGVec getMagnetic() const { return {mx, my, mz}; }
    LowGData getData() const { return {ax, ay, az, gx, gy, gz, mx, my, mz, timestamp}; }
    LowGOrientation getOrientation() const { return {roll, pitch, yaw}; }
    LowGQuaternion getQuaternion() const { return {qw, qx, qy, qz}; }


private:
    Adafruit_BNO055 bno_{55, BNO055_I2C_ADDR, &Wire};
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;   // identity until the first update
    uint32_t timestamp = 0;
};

extern LowG lowG;
