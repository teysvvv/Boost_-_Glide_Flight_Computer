#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
//bme280 id 0x76 0x60
enum class BaroError {
  NO_ERROR,
  CANNOT_CONNECT_BME280,
  READ_FAILED,
  NOT_CALIBRATED,
};
constexpr uint8_t BME280_I2C_ADDR = 0x76;

class Barometer {
public:
  BaroError init(TwoWire& wire = Wire);
  BaroError calibrateGround(uint8_t samples = 50);
  BaroError update();   // NO_ERROR = fresh, good sample; otherwise ignore the values

  float getPressure() const       { return pressure_; }      // hPa
  float getTemperature() const    { return temperature_; }   // °C
  float getAltitude() const       { return altitude_; }  
  float getHumidity() const       { return humidity_; }      // %RH
  uint32_t getTimestampUs() const { return timestamp_us_; }

private:
  BaroError readSample(float& p_hpa, float& t_c, float& h_rh);   // <-- was missing
  static float pressureToAltitude(float p_hpa, float p0_hpa);

  Adafruit_BME280 bme_;
  void configureSensor();
  uint8_t bad_count_ = 0;
  float pressure_ = 0.0f;
  float temperature_ = 0.0f;
  float altitude_ = 0.0f;
  float ground_hpa_ = 0.0f;
  float humidity_ = 0.0f;
  uint32_t timestamp_us_ = 0;
  bool calibrated_ = false;
};

extern Barometer barometer;   // defined in barometer.cpp
