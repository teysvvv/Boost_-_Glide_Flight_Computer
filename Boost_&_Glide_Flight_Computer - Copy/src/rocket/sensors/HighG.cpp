#include "HighG.h"
#include "config.h"

HighG highG;                           // the one real object

#ifdef SIM_MODE
static float noise(float amp) {
    return amp * (random(-1000, 1001) / 1000.0f);
}
static float clampG(float v) {
    return fmaxf(-200.0f, fminf(200.0f, v));
}
#endif

HighGError HighG::init() {
#ifdef SIM_MODE
    return HighGError::NO_ERROR;
#else
    if (!adxl_.begin(ADXL375_I2C_ADDR)) {
        return HighGError::CANNOT_CONNECT_ADXL375;
    }
    return HighGError::NO_ERROR;
#endif
}

void HighG::update() {
#ifdef SIM_MODE
    data_.timestamp_us = micros();
    float t = fmodf(millis() / 1000.0f, 20.0f);
    float az_true;
    if (t < 5.0f)      az_true = 1.0f;     // pad
    else if (t < 8.0f) az_true = 8.0f;     // burn
    else               az_true = -0.3f;    // coast
    data_.ax = clampG( 0.08f + noise(0.05f));
    data_.ay = clampG(-0.05f + noise(0.05f));
    data_.az = clampG(az_true + 0.10f + noise(0.05f));
#else
    sensors_event_t event;
    adxl_.getEvent(&event);

    data_.timestamp_us = micros();
    data_.ax = event.acceleration.x / SENSORS_GRAVITY_STANDARD;
    data_.ay = event.acceleration.y / SENSORS_GRAVITY_STANDARD;
    data_.az = event.acceleration.z / SENSORS_GRAVITY_STANDARD;
#endif
}