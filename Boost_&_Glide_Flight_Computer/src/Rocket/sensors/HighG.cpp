#include "HighG.h"

HighG highG;                           // the one real object

float magnitude(float x, float y, float z) {
    return sqrtf(x * x + y * y + z * z);
}

HighGError HighG::init() {
    if (!adxl_.begin(ADXL375_I2C_ADDR)) {
        return HighGError::CANNOT_CONNECT_ADXL375;
    }
    return HighGError::NO_ERROR;
}

void HighG::update() {
    sensors_event_t event;
    adxl_.getEvent(&event);

    data_.timestamp_us = micros();
    data_.ax = event.acceleration.x / SENSORS_GRAVITY_STANDARD;
    data_.ay = event.acceleration.y / SENSORS_GRAVITY_STANDARD;
    data_.az = event.acceleration.z / SENSORS_GRAVITY_STANDARD;
    magnitude_ = magnitude(data_.ax, data_.ay, data_.az);
}