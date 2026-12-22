#include "barometer.h"
#include "config.h"                                              // ADDED

Barometer barometer;

#ifdef SIM_MODE                                                  // ADDED
static float noise(float amp) {                                  // ADDED
  return amp * (random(-1000, 1001) / 1000.0f);                  // ADDED
}                                                                // ADDED
#endif                                                           // ADDED

BaroError Barometer::init(TwoWire& wire) {
#ifdef SIM_MODE                                                  // ADDED
  (void)wire;                                                    // ADDED (unused in sim)
  return BaroError::NO_ERROR;                                    // ADDED
#else                                                            // ADDED
  if (!bme_.begin(BME280_I2C_ADDR, &wire)) {
    return BaroError::CANNOT_CONNECT_BME280;
  }
  bme_.setSampling(Adafruit_BME280::MODE_NORMAL,  //measure continuously so fresh values keeps coming
                   Adafruit_BME280::SAMPLING_X1,     // temperature
                   Adafruit_BME280::SAMPLING_X4,     // pressure
                   Adafruit_BME280::SAMPLING_NONE,   // humidity (not needed)
                   Adafruit_BME280::FILTER_OFF,      // filter adds lag
                    Adafruit_BME280::STANDBY_MS_0_5);
  return BaroError::NO_ERROR;
#endif                                                           // ADDED
}

// Raw read: no calibration needed, never touches the stored members.
BaroError Barometer::readSample(float& p_hpa, float& t_c, float& h_rh) {
#ifdef SIM_MODE                                                  // ADDED
  p_hpa = 1013.25f + noise(0.05f);                               // ADDED  hPa
  t_c   = 28.0f    + noise(0.10f);                               // ADDED  C
  h_rh  = NAN;                                                   // ADDED  humidity sampling is off
#else                                                            // ADDED
  p_hpa = bme_.readPressure() / 100.0f;   // Pa -> hPa
  t_c   = bme_.readTemperature();
  h_rh = bme_.readHumidity();
#endif                                                           // ADDED
  if (isnan(p_hpa) || isnan(t_c) || p_hpa < 300.0f || p_hpa > 1100.0f) {
    return BaroError::READ_FAILED;
  }
  return BaroError::NO_ERROR;
}

BaroError Barometer::calibrateGround(uint8_t samples) {
  if (samples == 0) {
    return BaroError::READ_FAILED;
  }
  float total_pressure = 0.0f;
  for (uint8_t i = 0; i < samples; ++i) {
    float p, t, h;
    if (readSample(p, t, h) != BaroError::NO_ERROR) {
      return BaroError::READ_FAILED;
    }
    total_pressure += p;
    delay(20);   // let a new conversion finish so samples are independent
  }
  ground_hpa_ = total_pressure / samples;
  calibrated_ = true;
  return BaroError::NO_ERROR;
}

BaroError Barometer::update() {
  if (!calibrated_) {
    return BaroError::NOT_CALIBRATED;
  }

  float p, t, h;
  BaroError err = readSample(p, t, h);
  if (err != BaroError::NO_ERROR) {
    return err;                 // keep the last good values untouched
  }

  pressure_ = p;
  temperature_ = t;
  humidity_ = h;
  altitude_ = pressureToAltitude(p, ground_hpa_);
  timestamp_us_ = micros();
  return BaroError::NO_ERROR;
}

float Barometer::pressureToAltitude(float p_hpa, float p0_hpa) {
  return 44330.0f * (1.0f - powf(p_hpa / p0_hpa, 0.190295f));
}