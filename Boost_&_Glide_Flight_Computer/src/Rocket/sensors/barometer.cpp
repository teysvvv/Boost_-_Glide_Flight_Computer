#include "barometer.h"

Barometer barometer;

void Barometer::configureSensor() {                                  // NEW
  bme_.setSampling(Adafruit_BME280::MODE_NORMAL,   // measure continuously
                   Adafruit_BME280::SAMPLING_X1,   // temperature
                   Adafruit_BME280::SAMPLING_X4,   // pressure
                   Adafruit_BME280::SAMPLING_NONE, // humidity (not needed)
                   Adafruit_BME280::FILTER_OFF,    // filter adds lag
                    Adafruit_BME280::STANDBY_MS_0_5);
}

BaroError Barometer::init(TwoWire& wire) {
  if (!bme_.begin(BME280_I2C_ADDR, &wire)) {
    return BaroError::CANNOT_CONNECT_BME280;
  }
  configureSensor();                                                 // CHANGED
  return BaroError::NO_ERROR;
}

// Raw read: no calibration needed, never touches the stored members.
BaroError Barometer::readSample(float& p_hpa, float& t_c, float& h_rh) {
  p_hpa = bme_.readPressure() / 100.0f;   // Pa -> hPa
  t_c   = bme_.readTemperature();
  h_rh  = bme_.readHumidity();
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

  if (err == BaroError::NO_ERROR && pressure_ > 0.0f) {              // NEW
    float gap = (micros() - timestamp_us_) * 1e-6f;
    float limit = fminf(5.0f + 40.0f * gap, 100.0f);
    if (fabsf(p - pressure_) > limit) err = BaroError::READ_FAILED;
  }

  if (err != BaroError::NO_ERROR) {                                  // CHANGED
    if (++bad_count_ >= 5) {
      configureSensor();
      bad_count_ = 0;
    }
    return err;                 // keep the last good values untouched
  }
  bad_count_ = 0;                                                    // NEW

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
