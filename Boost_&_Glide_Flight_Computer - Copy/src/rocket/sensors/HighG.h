#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL375.h>

enum class HighGError {
  NO_ERROR,
  CANNOT_CONNECT_ADXL375,
};

struct HighGData {
  float ax, ay, az;      // g
  uint32_t timestamp_us;
};

struct Acceleration {
  float x, y, z;         // g
};

constexpr uint8_t ADXL375_I2C_ADDR = 0x53;   // SDO tied to GND

float magnitude(float x, float y, float z);  // declaration only

class HighG {
public:
    HighGError init();
    void update();
    HighGData getData() const { return data_; }
    Acceleration getAccel() const { return {data_.ax, data_.ay, data_.az}; }
    float getMagnitude() const { return magnitude_; }

private:
    Adafruit_ADXL375 adxl_{12345};
    HighGData data_ = {0.0f, 0.0f, 0.0f, 0};
    float magnitude_ = 0.0f;
};

extern HighG highG;                  // promise: it exists in the .cpp