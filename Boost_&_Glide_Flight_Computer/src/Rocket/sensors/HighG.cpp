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

    // uncorrected readings, in g, in the sensor's own axes
    const float rawX = event.acceleration.x / SENSORS_GRAVITY_STANDARD;
    const float rawY = event.acceleration.y / SENSORS_GRAVITY_STANDARD;
    const float rawZ = event.acceleration.z / SENSORS_GRAVITY_STANDARD;

    // calibrate
    const float cx = (rawX - 0.67f) / 1.00f;
    const float cy = (rawY - 0.03f) / 0.94f;
    const float cz = (rawZ + 0.27f) / 1.00f;

    // remap to the low-g axes, store in the same fields
    data_.timestamp_us = micros();
    data_.ax =  cy;
    data_.ay = -cx;
    data_.az =  cz;

    magnitude_ = magnitude(data_.ax, data_.ay, data_.az);
}
