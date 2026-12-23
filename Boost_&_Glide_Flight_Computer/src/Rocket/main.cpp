#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "config.h"
#include "DataLogger.h"
#include "sensors/barometer.h"
#include "sensors/HighG.h"
#include "sensors/LowG.h"
#include "sensors/GPS.h"
#include "../common/math3d.h"
#include "Estimation/FrameRef.h"
#include "Estimation/AcceEstimator.h"
#include "Estimation/AccelerometerVelocity.h"
#include "Estimation/BaroVelocity.h"
#include "fuse/VelocityFusion.h"

// ---- test switches ----
const bool  DISABLE_PAD_RESET = true;    // true for elevator and walking tests
const float LATCH_ACC = 20.0f;           // m/s^2; use 1.0 for the walking test

fc::AccelEstimator estLow;
fc::AccelEstimator estHigh;
fc::AccelerometerVelocity velLow;
fc::AccelerometerVelocity velHigh;
fc::BaroVelocity velBaro;
fc::VelocityFusion fusion;

float lastVBaro = NAN;   // kept between loops
int baroSamples = 0;

bool flying = false;
int launchCount = 0;
uint32_t lastT_us = 0;
unsigned long lastPrint = 0;

DataLogger logger;
bool loggerOk = false;
unsigned long lastFlush = 0;

bool highOk = false;
bool lowOk = false;
bool baroOk = false;
bool gpsOk = false;

fc::Vec3 lowAccel() {
  LowGVec a = lowG.getAcceleration();
  return fc::Vec3(a.x * fc::STD_GRAVITY, a.y * fc::STD_GRAVITY, a.z * fc::STD_GRAVITY);
}

fc::Vec3 highAccel() {
  HighGData h = highG.getData();
  return fc::Vec3(h.ax * fc::STD_GRAVITY, h.ay * fc::STD_GRAVITY, h.az * fc::STD_GRAVITY);
}

fc::Mat3 readR() {
  LowGQuaternion qs = lowG.getQuaternion();
  fc::Quat q = fc::quat_normalize(fc::Quat(qs.qw, qs.qx, qs.qy, qs.qz));
  return fc::quat_to_R(q);
}

void setGravity(fc::AccelEstimator& est, const fc::RestCalibrator& cal, const char* name) {
  fc::RestResult r = cal.result();
  fc::Vec3 g = r.valid ? r.g_g : fc::Vec3(0.0f, 0.0f, -fc::STD_GRAVITY);
  est.init(g);
  Serial.printf("%s g_g = %.3f %.3f %.3f  %s\n", name, g.x, g.y, g.z,
                r.valid ? "calibrated" : "FAILED, using default");
}

void calibrateGravity() {
  const int N = 200;
  fc::RestCalibrator calLow, calHigh;
  calLow.begin(N);
  calHigh.begin(N, 1.0f, 1.2f);

  Serial.println("Calibrating, keep still...");
  for (int i = 0; i < N; i++) {
    lowG.update();
    fc::Mat3 R = readR();
    calLow.add(lowAccel(), R);
    if (highOk) {
      highG.update();
      calHigh.add(highAccel(), R);
    }
    delay(10);
  }

  setGravity(estLow, calLow, "low-g");
  if (highOk) setGravity(estHigh, calHigh, "high-g");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_PIN_SDA, I2C_PIN_SCL);
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  delay(1000);

  highOk = (highG.init() == HighGError::NO_ERROR);
  Serial.println(highOk ? "ADXL375 ready" : "ADXL375 not connected");

  lowOk = (lowG.init() == LowGError::NO_ERROR);
  Serial.println(lowOk ? "BNO055 ready" : "BNO055 not connected");

  if (barometer.init() == BaroError::NO_ERROR &&
      barometer.calibrateGround() == BaroError::NO_ERROR) {
    baroOk = true;
    Serial.println("BME280 ready");
  } else {
    Serial.println("BME280 not connected");
  }

  DataLoggerError sdErr = logger.init();
  if (sdErr == DataLoggerError::NO_ERROR) {
    loggerOk = true;
    Serial.println("Data logger ready");
  } else if (sdErr == DataLoggerError::SD_INIT_FAILED) {
    Serial.println("Data logger not ready: SD card not found");
  } else {
    Serial.println("Data logger not ready: could not open file");
  }

#ifdef USE_GPS
  gps.begin(GPS_SERIAL, GPS_BAUD);
  gpsOk = true;
  Serial.println("GPS ready");
#endif

  if (lowOk) {
    delay(1000);          // let the BNO055 orientation settle
    calibrateGravity();
  }
  velLow.reset();
  velHigh.reset();
  velBaro.reset();
  fusion.reset();
}

void loop() {

  fc::Vec3 agL(NAN, NAN, NAN);
  fc::Vec3 agH(NAN, NAN, NAN);
  fc::Vec3 vLow(NAN, NAN, NAN);
  fc::Vec3 vHigh(NAN, NAN, NAN);
  float vBaro = NAN;

  if (highOk) {
    highG.update();
  }

  if (lowOk) {
    lowG.update();
    LowGVec g = lowG.getGyroscope();

    fc::Mat3 R = readR();
    agL = estLow.update(lowAccel(), R);
    if (highOk) agH = estHigh.update(highAccel(), R);

    uint32_t now = micros();
    float dt = (lastT_us == 0) ? 0.0f : (now - lastT_us) * 1e-6f;
    lastT_us = now;

    fc::Vec3 w_b(g.x * 0.0174533f, g.y * 0.0174533f, g.z * 0.0174533f);
    // high-g takes over when any low-g axis nears its 4 g limit (reading is in g)
    LowGVec aRaw = lowG.getAcceleration();
    bool useHigh = highOk && (fabsf(aRaw.x) > 3.5f || fabsf(aRaw.y) > 3.5f || fabsf(aRaw.z) > 3.5f);
    if (dt > 0.0f && dt < 0.2f) {
      fusion.predict(useHigh ? agH.z : agL.z, dt, lastVBaro);
    }

    bool still = (fc::vec_norm(agL) < 0.5f) && (fc::vec_norm(w_b) < 0.05f);

    if (fc::vec_norm(agL) > LATCH_ACC) {
      if (++launchCount >= 3) flying = true;
    } else {
      launchCount = 0;
    }

    if (!DISABLE_PAD_RESET && !flying && still) {
      velLow.reset();
      velHigh.reset();
    } else {
      velLow.update(agL, dt);
      if (highOk) velHigh.update(agH, dt);
    }
    vLow = velLow.velocity();
    if (highOk) vHigh = velHigh.velocity();
      Serial.printf("a_g low  %.2f %.2f %.2f | v low  %.2f %.2f %.2f\n",
                    agL.x, agL.y, agL.z, vLow.x, vLow.y, vLow.z);
      if (highOk) {
        Serial.printf("a_g high %.2f %.2f %.2f | v high %.2f %.2f %.2f\n",
                      agH.x, agH.y, agH.z, vHigh.x, vHigh.y, vHigh.z);
    }
  }

  if (baroOk) {
    if (barometer.update() == BaroError::NO_ERROR) {
      vBaro = velBaro.update(barometer.getAltitude(), micros() * 1e-6f);
      // wait for the fit window to fill (some samples may be skipped, so wait 2x)
      if (++baroSamples >= 2 * fc::BaroVelocity::N) lastVBaro = vBaro;
      fusion.correct(barometer.getAltitude());
      Serial.printf("KF h=%.2f v=%.2f | comp v=%.2f\n",
                    fusion.kalmanH(), fusion.kalmanV(), fusion.compV());
        Serial.printf("baro  alt=%.2f m  p=%.2f hPa  v=%.2f m/s\n",
                      barometer.getAltitude(), barometer.getPressure(), vBaro);
    }
  }

  if (gpsOk) {
    gps.update();
      if (gps.hasValidFix()) {
        Serial.printf("GPS   lat=%.6f lon=%.6f sats=%d\n",
                      gps.getLat(), gps.getLon(), gps.getNumSats());
      } else {
        Serial.println("GPS   no valid fix");
      }
}

  if (loggerOk) {
    LogRecord rec;
    rec.timestamp = millis();
    if (highOk) {
      HighGData h = highG.getData();
      rec.highG_ax = h.ax;
      rec.highG_ay = h.ay;
      rec.highG_az = h.az;
    } else {
      rec.highG_ax = rec.highG_ay = rec.highG_az = NAN;
    }
    if (lowOk) {
      LowGVec a = lowG.getAcceleration();
      LowGVec g = lowG.getGyroscope();
      LowGVec m = lowG.getMagnetic();
      LowGOrientation o = lowG.getOrientation();
      rec.lowG_ax = a.x;  rec.lowG_ay = a.y;  rec.lowG_az = a.z;
      rec.lowG_gx = g.x;  rec.lowG_gy = g.y;  rec.lowG_gz = g.z;
      rec.lowG_mx = m.x;  rec.lowG_my = m.y;  rec.lowG_mz = m.z;
      rec.lowG_roll = o.roll;
      rec.lowG_pitch = o.pitch;
      rec.lowG_yaw = o.yaw;
      rec.agLow_x  = agL.x;  rec.agLow_y  = agL.y;  rec.agLow_z  = agL.z;
      rec.agHigh_x = agH.x;  rec.agHigh_y = agH.y;  rec.agHigh_z = agH.z;
      rec.vLow_x  = vLow.x;  rec.vLow_y  = vLow.y;  rec.vLow_z  = vLow.z;
      rec.vHigh_x = vHigh.x; rec.vHigh_y = vHigh.y; rec.vHigh_z = vHigh.z;
    } else {
      rec.lowG_ax = rec.lowG_ay = rec.lowG_az = NAN;
      rec.lowG_gx = rec.lowG_gy = rec.lowG_gz = NAN;
      rec.lowG_mx = rec.lowG_my = rec.lowG_mz = NAN;
      rec.lowG_roll = rec.lowG_pitch = rec.lowG_yaw = NAN;
      rec.agLow_x  = rec.agLow_y  = rec.agLow_z  = NAN;
      rec.agHigh_x = rec.agHigh_y = rec.agHigh_z = NAN;
      rec.vLow_x  = rec.vLow_y  = rec.vLow_z  = NAN;
      rec.vHigh_x = rec.vHigh_y = rec.vHigh_z = NAN;
    }
    rec.vBaro = vBaro;
    rec.kf_h   = fusion.kalmanH();
    rec.kf_v   = fusion.kalmanV();
    rec.comp_v = fusion.compV();

    if (baroOk) {
      rec.pressure    = barometer.getPressure();
      rec.temperature = barometer.getTemperature();
      rec.altitude    = barometer.getAltitude();
    } else {
      rec.pressure = rec.temperature = rec.altitude = NAN;
    }

    bool fix  = gpsOk && gps.hasValidFix();
    bool home = fix && gps.hasHome();

    rec.gps_lat  = fix ? gps.getLat() : NAN;
    rec.gps_lon  = fix ? gps.getLon() : NAN;
    rec.gps_alt  = fix ? gps.getAlt() : NAN;
    rec.gps_sats = fix ? gps.getNumSats() : 0;
    rec.gps_hdop = fix ? gps.getHDOP() : NAN;

    rec.gps_pos_x           = home ? gps.getPosX()           : NAN;
    rec.gps_pos_y           = home ? gps.getPosY()           : NAN;
    rec.gps_pos_z           = home ? gps.getPosZ()           : NAN;
    rec.gps_bearing         = home ? gps.getBearing()        : NAN;
    rec.gps_max_z           = home ? gps.getMaxZ()           : NAN;
    rec.gps_ground_distance = home ? gps.getGroundDistance() : NAN;

    if (fix) {
      String ts = gps.getCambodiaTimestamp();
      strncpy(rec.gps_timestamp, ts.c_str(), sizeof(rec.gps_timestamp) - 1);
      rec.gps_timestamp[sizeof(rec.gps_timestamp) - 1] = '\0';
    } else {
      rec.gps_timestamp[0] = '\0';
    }

    if (logger.logData(rec) != DataLoggerError::NO_ERROR) {
      Serial.println("SD write failed");
    }
    if (millis() - lastFlush >= 1000) {
      logger.flush();
      lastFlush = millis();
    }
  }
  // no delay(): the loop now runs as fast as the sensors allow
}
