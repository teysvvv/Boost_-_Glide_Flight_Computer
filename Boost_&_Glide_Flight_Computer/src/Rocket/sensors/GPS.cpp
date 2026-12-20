#include "GPS.h"
#include <math.h>

RocketGPS gps;

void RocketGPS::begin(HardwareSerial& port, uint32_t baud) {
  serialPort = &port;
  serialPort->begin(baud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
}

void RocketGPS::update() {
  if (!serialPort) return;
  while (serialPort->available() > 0) {
    tinyGps.encode(serialPort->read());
  }

  // Continuously track maximum sea-level altitude once launch pad is locked
  if (homeSaved && hasValidFix()) {
    double currentAlt = tinyGps.altitude.meters();
    if (currentAlt > maxAlt) {
      maxAlt = currentAlt;
    }
  }
}

bool RocketGPS::hasValidFix() {
  return tinyGps.location.isValid() &&
         tinyGps.altitude.isValid() &&
         tinyGps.date.isValid() &&
         tinyGps.time.isValid() &&
         (tinyGps.satellites.value() >= GPS_MIN_SATS) &&
         (tinyGps.hdop.hdop() <= GPS_HDOP_MAX);
}

void RocketGPS::saveHome() {
  homeLat = tinyGps.location.lat();
  homeLon = tinyGps.location.lng();
  homeAlt = tinyGps.altitude.meters();
  maxAlt  = homeAlt;
  homeSaved = true;
}

double RocketGPS::getPosX() {
  if (!homeSaved) return 0.0;
  double dLon = radians(tinyGps.location.lng() - homeLon);
  double avgLat = radians((tinyGps.location.lat() + homeLat) * 0.5);
  return dLon * EARTH_RADIUS * cos(avgLat);
}

double RocketGPS::getPosY() {
  if (!homeSaved) return 0.0;
  double dLat = radians(tinyGps.location.lat() - homeLat);
  return dLat * EARTH_RADIUS;
}

double RocketGPS::getPosZ() {
  if (!homeSaved) return 0.0;
  return tinyGps.altitude.meters() - homeAlt;
}

double RocketGPS::getMaxZ() {
  if (!homeSaved) return 0.0;
  return maxAlt - homeAlt;
}

double RocketGPS::getGroundDistance() {
  if (!homeSaved) return 0.0;
  return TinyGPSPlus::distanceBetween(homeLat, homeLon,
                                      tinyGps.location.lat(), tinyGps.location.lng());
}

double RocketGPS::getBearing() {
  if (!homeSaved) return 0.0;
  return TinyGPSPlus::courseTo(homeLat, homeLon,
                               tinyGps.location.lat(), tinyGps.location.lng());
}

String RocketGPS::getCambodiaTimestamp() {
  int year   = tinyGps.date.year();
  int month  = tinyGps.date.month();
  int day    = tinyGps.date.day();
  int hour   = tinyGps.time.hour() + CAMBODIA_TZ_OFFSET;
  int minute = tinyGps.time.minute();
  int second = tinyGps.time.second();

  if (hour >= 24) {
    hour -= 24;
    day += 1;

    int daysInMonth[] = {0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)) {
      daysInMonth[2] = 29;
    }
    if (day > daysInMonth[month]) {
      day = 1;
      month += 1;
      if (month > 12) {
        month = 1;
        year += 1;
      }
    }
  }

  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d ICT",
           year, month, day, hour, minute, second);
  return String(buf);
}