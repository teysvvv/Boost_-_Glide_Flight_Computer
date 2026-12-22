#include "GPS.h"
#include <math.h>

RocketGPS gps;

void RocketGPS::begin(HardwareSerial& port, uint32_t baud) {
  serialPort = &port;
  serialPort->begin(baud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
}

void RocketGPS::setSimMode(bool enable) {
  simMode = enable;
  // Reset so real and simulated data never mix
  homeSaved = false;
  maxAlt = 0;
  simValid = false;
}
void RocketGPS::setSimData(double lat, double lon, double alt,
                          uint8_t sats, double hdop) {
  simLat = lat;  simLon = lon;  simAlt = alt;
  simSats = sats;  simHdop = hdop;
  simValid = true;
}
void RocketGPS::setSimPosition(double x, double y, double z) {
  if (!homeSaved) return;
  double lat = homeLat + degrees(y / EARTH_RADIUS);
  double lon = homeLon + degrees(x / (EARTH_RADIUS * cos(radians(homeLat))));
  setSimData(lat, lon, homeAlt + z);
}
double RocketGPS::curLat() { return simMode ? simLat : tinyGps.location.lat(); }
double RocketGPS::curLon() { return simMode ? simLon : tinyGps.location.lng(); }
double RocketGPS::curAlt() { return simMode ? simAlt : tinyGps.altitude.meters(); }

void RocketGPS::update() {
  if (!simMode) {
    if (!serialPort) return;
    while (serialPort->available() > 0) {
      tinyGps.encode(serialPort->read());
    }
  }

  // Continuously track maximum sea-level altitude once launch pad is locked
  if (homeSaved && hasValidFix()) {
    double currentAlt = curAlt();
    if (currentAlt > maxAlt) {
      maxAlt = currentAlt;
    }
  }
}

bool RocketGPS::hasValidFix() {
  if (simMode) {
    return simValid &&
           (simSats >= GPS_MIN_SATS) &&
           (simHdop <= GPS_HDOP_MAX);
  }
  return tinyGps.location.isValid() &&
         tinyGps.altitude.isValid() &&
         tinyGps.date.isValid() &&
         tinyGps.time.isValid() &&
         (tinyGps.satellites.value() >= GPS_MIN_SATS) &&
         (tinyGps.hdop.hdop() <= GPS_HDOP_MAX);
}

void RocketGPS::saveHome() {
  homeLat = curLat();
  homeLon = curLon();
  homeAlt = curAlt();
  maxAlt  = homeAlt;
  homeSaved = true;
}

double RocketGPS::getPosX() {
  if (!homeSaved) return 0.0;
  double dLon = radians(curLon() - homeLon);
  double avgLat = radians((curLat() + homeLat) * 0.5);
  return dLon * EARTH_RADIUS * cos(avgLat);
}

double RocketGPS::getPosY() {
  if (!homeSaved) return 0.0;
  double dLat = radians(curLat() - homeLat);
  return dLat * EARTH_RADIUS;
}

double RocketGPS::getPosZ() {
  if (!homeSaved) return 0.0;
  return curAlt() - homeAlt;
}

double RocketGPS::getMaxZ() {
  if (!homeSaved) return 0.0;
  return maxAlt - homeAlt;
}

double RocketGPS::getGroundDistance() {
  if (!homeSaved) return 0.0;
  return TinyGPSPlus::distanceBetween(homeLat, homeLon, curLat(), curLon());
}

double RocketGPS::getBearing() {
  if (!homeSaved) return 0.0;
  return TinyGPSPlus::courseTo(homeLat, homeLon, curLat(), curLon());
}

String RocketGPS::getCambodiaTimestamp() {
  // No GPS date/time in sim mode, so use the uptime instead
  if (simMode) return "SIM " + String(millis());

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