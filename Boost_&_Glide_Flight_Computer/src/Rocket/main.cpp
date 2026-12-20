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
#include "Estimation/VelocityEstimator.h"

fc::VelocityEstimator estLow;   // one estimator for the BNO055 accelerometer
uint32_t lastT_us = 0;          // timestamp of the previous BNO055 read

DataLogger logger;
bool loggerOk = false;    // did the SD card initialize and open a file?
unsigned long lastFlush = 0;  // timestamp of the last log

bool highOk = false;      // did the ADXL375 start?
bool lowOk = false;       // did the BNO055 start?
bool baroOk = false;      // did the BME280 start and calibrate?
bool gpsOk = false;       // did the GPS start?

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_PIN_SDA, I2C_PIN_SCL);
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  delay(1000);                                  // give the serial monitor time to connect
//highg initialize
  if (highG.init() == HighGError::NO_ERROR) {
    highOk = true;
    Serial.println("ADXL375 ready");
  } else {
    Serial.println("ADXL375 not connected");
  }
//lowg initialize
  if (lowG.init() == LowGError::NO_ERROR) {
    lowOk = true;
    Serial.println("BNO055 ready");
    estLow.init(fc::Vec3(0.0f, 0.0f, -9.81f));   // TEMPORARY hardcoded gravity, z axis up
  } else {
    Serial.println("BNO055 not connected");
  }
//baro initialize
  if (barometer.init() == BaroError::NO_ERROR &&
      barometer.calibrateGround() == BaroError::NO_ERROR) {
    baroOk = true;
    Serial.println("BME280 ready");
  } else {
    Serial.println("BME280 not connected");
  }
//datalog initialize
  DataLoggerError sdErr = logger.init();
  if (sdErr == DataLoggerError::NO_ERROR) {
    loggerOk = true;
    Serial.println("Data logger ready");
  } else if (sdErr == DataLoggerError::SD_INIT_FAILED) {
    Serial.println("Data logger not ready: SD card not found");
  } else {
    Serial.println("Data logger not ready: could not open file");
  }
//gps initialize
  #ifdef USE_GPS
  gps.begin(GPS_SERIAL, GPS_BAUD);
  gpsOk = true;
  Serial.println("GPS ready");
  #endif
}

void loop() {
  //highG
  if (highOk) {
    highG.update();                             // read the chip, store the sample
    HighGData h = highG.getData();              // get the stored sample
    Serial.printf("high-g acc  x=%.2f y=%.2f z=%.2f g  |a|=%.2f g\n",
                  h.ax, h.ay, h.az, highG.getMagnitude());
  }
  //lowG
  if (lowOk) {
    lowG.update();
    LowGVec a = lowG.getAcceleration();
    LowGVec g = lowG.getGyroscope();
    LowGVec m = lowG.getMagnetic();
    LowGOrientation o = lowG.getOrientation();
    Serial.printf("low-g acc   x=%.2f y=%.2f z=%.2f g\n", a.x, a.y, a.z);
    Serial.printf("gyro    x=%.1f y=%.1f z=%.1f deg/s\n", g.x, g.y, g.z);
    Serial.printf("mag     x=%.1f y=%.1f z=%.1f uT\n", m.x, m.y, m.z);
    Serial.printf("orient  roll=%.1f pitch=%.1f yaw=%.1f deg\n", o.roll, o.pitch, o.yaw);
  }
  //baro
  if (baroOk) {
    if (barometer.update() == BaroError::NO_ERROR) {
      Serial.printf("baro    p=%.2f hPa  T=%.1f C  alt=%.2f m\n",
                    barometer.getPressure(), barometer.getTemperature(),
                    barometer.getAltitude());
    } else {
      Serial.println("baro read failed");
    }
  }
if (gpsOk) {
  gps.update();
  if (gps.hasValidFix()) {
    Serial.printf("GPS     lat=%.6f lon=%.6f alt=%.1f m  sats=%d  HDOP=%.1f\n",
                  gps.getLat(), gps.getLon(), gps.getAlt(),
                  gps.getNumSats(), gps.getHDOP());
    if (gps.hasHome()) {
      Serial.printf("        pos=%+.1f,%+.1f,%+.1f m  maxZ=%.1f m  ground=%.1f m  brg=%.1f deg\n",
                    gps.getPosX(), gps.getPosY(), gps.getPosZ(), gps.getMaxZ(),
                    gps.getGroundDistance(), gps.getBearing());
    }
    
    String ts = gps.getCambodiaTimestamp();            // one call, one String
    Serial.printf("        Cambodia time: %s\n", ts.c_str());
  } else {
    Serial.println("GPS     no valid fix");
  }
  delay(100);
}
  //data logger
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
      rec.lowG_ax = a.x;  rec.lowG_ay = a.y;  rec.lowG_az = a.z;
      rec.lowG_gx = g.x;  rec.lowG_gy = g.y;  rec.lowG_gz = g.z;
      rec.lowG_mx = m.x;  rec.lowG_my = m.y;  rec.lowG_mz = m.z;
      LowGOrientation o = lowG.getOrientation();
      rec.lowG_roll = o.roll;
      rec.lowG_pitch = o.pitch;
      rec.lowG_yaw = o.yaw;
    // build the quaternion and rotation matrix (same R for everything)
      LowGQuaternion qs = lowG.getQuaternion();
      fc::Quat q = fc::quat_normalize(fc::Quat(qs.w, qs.x, qs.y, qs.z));
      fc::Mat3 R = fc::quat_to_R(q);    // assumed body -> global; the tilt test confirms it

    // convert units once, here
      fc::Vec3 f_b(a.x * 9.81f,      a.y * 9.81f,      a.z * 9.81f);       // g -> m/s^2
      fc::Vec3 w_b(g.x * 0.0174533f, g.y * 0.0174533f, g.z * 0.0174533f);  // deg/s -> rad/s

    // dt from the sensor timestamps
      uint32_t now = lowG.getData().timestamp_us;
      float dt = (lastT_us == 0) ? 0.0f : (now - lastT_us) * 1e-6f;
      lastT_us = now;

      fc::EstimatorOutput est = estLow.update(f_b, w_b, R, dt);

    Serial.printf("vel_g   x=%.3f y=%.3f z=%.3f m/s   chk=%.5f\n",
                  est.v_g.x, est.v_g.y, est.v_g.z, est.check_err);
    } else {
      rec.lowG_ax = rec.lowG_ay = rec.lowG_az = NAN;
      rec.lowG_gx = rec.lowG_gy = rec.lowG_gz = NAN;
      rec.lowG_mx = rec.lowG_my = rec.lowG_mz = NAN;
      rec.lowG_roll = rec.lowG_pitch = rec.lowG_yaw = NAN;
    }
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
}
