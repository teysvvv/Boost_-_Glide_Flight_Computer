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
#include "FSM/FlightFSM.h"

fc::FlightFSM fsm;
bool pyroOn = false;
uint32_t pyroStart = 0;

fc::AccelEstimator estLow;
fc::AccelEstimator estHigh;
fc::AccelerometerVelocity velLow;
fc::AccelerometerVelocity velHigh;
fc::BaroVelocity velBaro;
fc::VelocityFusion fusion;

uint32_t lastT_us = 0;

DataLogger logger;
bool loggerOk = false;
unsigned long lastFlush = 0;

bool highOk = false;
bool lowOk = false;
bool baroOk = false;
bool gpsOk = false;

// low-g / high-g selection
const float TO_HIGH_G = 3.5f;   // g, switch up (low-g clips at 4 g)
const float TO_LOW_G  = 3.0f;   // g, switch back
bool useHigh = false;
int switchCount = 0;

fc::Vec3 lowAccel() {
  LowGVec a = lowG.getAcceleration();
  return fc::Vec3(a.x * fc::STD_GRAVITY, a.y * fc::STD_GRAVITY, a.z * fc::STD_GRAVITY);
}

// ADXL375 correction, in g. Replace with your six-face results.
const float OFF_X = 0.0f, OFF_Y = 0.0f, OFF_Z = 0.0f;
const float SCALE_X = 1.0f, SCALE_Y = 1.0f, SCALE_Z = 1.0f;

fc::Vec3 highAccel() {
  HighGData h = highG.getData();
  float ax = (h.ax - OFF_X) / SCALE_X;
  float ay = (h.ay - OFF_Y) / SCALE_Y;
  float az = (h.az - OFF_Z) / SCALE_Z;
  return fc::Vec3(ax * fc::STD_GRAVITY, ay * fc::STD_GRAVITY, az * fc::STD_GRAVITY);
}

fc::Mat3 readR() {
  LowGQuaternion qs = lowG.getQuaternion();
  fc::Quat q = fc::quat_normalize(fc::Quat(qs.qw, qs.qx, qs.qy, qs.qz));
  fc::Mat3 R = fc::quat_to_R(q);       // body -> ENU

  fc::Mat3 Rned;                       // body -> NED
  for (int j = 0; j < 3; j++) {
    Rned.m[0][j] =  R.m[1][j];         // North = old North
    Rned.m[1][j] =  R.m[0][j];         // East  = old East
    Rned.m[2][j] = -R.m[2][j];         // Down  = -Up
  }
  return Rned;
}

void setGravity(fc::AccelEstimator& est, const fc::RestCalibrator& cal, const char* name) {
  fc::RestResult r = cal.result();
  fc::Vec3 g = r.valid ? r.g_g : fc::Vec3(0.0f, 0.0f, fc::STD_GRAVITY);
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
  digitalWrite(PYRO_PIN, LOW);
  pinMode(PYRO_PIN, OUTPUT);
  pinMode(ARM_PIN, INPUT_PULLDOWN);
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

  // initial NED height: average of 50 barometer readings, keep still
  float sum = 0.0f;
  int n = 0;
  for (int i = 0; baroOk && i < 200 && n < 50; i++) {
    if (barometer.update() == BaroError::NO_ERROR) {
      sum += -barometer.getAltitude();   // down positive
      n++;
    }
    delay(30);
  }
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
    fc::Mat3 R = readR();
    agL = estLow.update(lowAccel(), R);
    if (highOk) agH = estHigh.update(highAccel(), R);

    uint32_t now = micros();
    float dt = (lastT_us == 0) ? 0.0f : (now - lastT_us) * 1e-6f;
    lastT_us = now;

    // high-g takes over when any low-g axis nears its 4 g limit (reading is in g)
    LowGVec aRaw = lowG.getAcceleration();
    float peak = fmaxf(fabsf(aRaw.x), fmaxf(fabsf(aRaw.y), fabsf(aRaw.z)));
    bool wantSwitch = useHigh ? (peak < TO_LOW_G) : (peak > TO_HIGH_G);
    switchCount = wantSwitch ? switchCount + 1 : 0;
    if (switchCount >= (useHigh ? 10 : 2)) {   // 2 samples up, 10 samples down
      useHigh = !useHigh;
      switchCount = 0;
    }
    if (!highOk) useHigh = false;
    if (dt > 0.0f && dt < 0.2f) {
      fusion.predict(useHigh ? agH.z : agL.z, dt);
    }

    velLow.update(agL, dt);
    if (highOk) velHigh.update(agH, dt);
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
      float dBaro = -barometer.getAltitude();   // NED down position, m
      vBaro = velBaro.update(dBaro, micros() * 1e-6f);
      fusion.correct(dBaro);
      Serial.printf("KF h=%.2f v=%.2f\n", fusion.kalmanH(), fusion.kalmanV());
      Serial.printf("baro  alt=%.2f m  p=%.2f hPa  v=%.2f m/s\n",
                    barometer.getAltitude(), barometer.getPressure(), vBaro);
    }
  }

  if (gpsOk) {
    gps.update();
    if (gps.hasValidFix()) {
      if (!gps.hasHome()) gps.saveHome();   // first good fix = launch pad
      Serial.printf("GPS   lat=%.6f lon=%.6f sats=%d\n",
                    gps.getLat(), gps.getLon(), gps.getNumSats());
    } else {
      Serial.println("GPS   no valid fix");
    }
  }

  // ---- state machine (all values up positive) ----
  fc::FsmInput in;
  in.t_ms      = millis();
  in.sensorsOk = lowOk && highOk && baroOk && loggerOk;
  in.pinPulled = digitalRead(ARM_PIN) == HIGH;
  in.h = -fusion.kalmanH();                  // NED down -> up
  in.v = -fusion.kalmanV();
  in.a = -(useHigh ? agH.z : agL.z);

  const fc::FlightState before = fsm.state();
  fsm.update(in);
  if (fsm.state() != before) Serial.printf("STATE -> %s\n", fsm.name());

  if (before != fc::FlightState::Land && fsm.state() == fc::FlightState::Land) {
    logger.flush();   // save the last rows
  }

  if (fsm.takeDeployRequest()) {
    digitalWrite(PYRO_PIN, HIGH);
    pyroOn = true;
    pyroStart = millis();
  }
  if (pyroOn && millis() - pyroStart >= PYRO_PULSE_MS) {
    digitalWrite(PYRO_PIN, LOW);
    pyroOn = false;
  }

  // ---- logging, Armed until Land ----
  if (loggerOk && fsm.logging()) {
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
    } else {
      rec.lowG_ax = rec.lowG_ay = rec.lowG_az = NAN;
      rec.lowG_gx = rec.lowG_gy = rec.lowG_gz = NAN;
      rec.lowG_mx = rec.lowG_my = rec.lowG_mz = NAN;
      rec.lowG_roll = rec.lowG_pitch = rec.lowG_yaw = NAN;
    }
    // these are already NAN when a sensor is missing
    rec.agLow_x  = agL.x;  rec.agLow_y  = agL.y;  rec.agLow_z  = agL.z;
    rec.agHigh_x = agH.x;  rec.agHigh_y = agH.y;  rec.agHigh_z = agH.z;
    rec.vLow_x  = vLow.x;  rec.vLow_y  = vLow.y;  rec.vLow_z  = vLow.z;
    rec.vHigh_x = vHigh.x; rec.vHigh_y = vHigh.y; rec.vHigh_z = vHigh.z;
    rec.vBaro = vBaro;
    rec.kf_h  = fusion.kalmanH();
    rec.kf_v  = fusion.kalmanV();
    rec.use_high = useHigh ? 1 : 0;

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

    rec.gps_pos_x           = home ? gps.getPosY()           : NAN;   // North
    rec.gps_pos_y           = home ? gps.getPosX()           : NAN;   // East
    rec.gps_pos_z           = home ? -gps.getPosZ()          : NAN;   // Down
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