#ifndef GPS_H
#define GPS_H

#include <Arduino.h>
#include <TinyGPSPlus.h>
#include "Rocket/config.h"

class RocketGPS {
  private:
    TinyGPSPlus tinyGps;
    HardwareSerial* serialPort = nullptr;
    bool homeSaved = false;
    double homeLat = 0.0;
    double homeLon = 0.0;
    double homeAlt = 0.0;
    double maxAlt  = 0.0;

    const double EARTH_RADIUS = 6371000.0; // WGS84 mean radius in meters

  public:
    void begin(HardwareSerial& port, uint32_t baud);
    void update();

    bool hasValidFix();
    void saveHome();
    bool hasHome() const { return homeSaved; }

    // Raw GPS Getters
    double getLat()     { return tinyGps.location.lat(); }
    double getLon()     { return tinyGps.location.lng(); }
    double getAlt()     { return tinyGps.altitude.meters(); }
    int getNumSats()    { return tinyGps.satellites.value(); }
    double getHDOP()    { return tinyGps.hdop.hdop(); }

    // Local ENU X, Y, Z Coordinates (Meters from Launch Pad)
    double getPosX();           // East (+) / West (-)
    double getPosY();           // North (+) / South (-)
    double getPosZ();           // Up (+) / Down (-) AGL
    double getMaxZ();           // Peak altitude AGL (Apogee)
    double getGroundDistance(); // Straight-line ground distance (m)
    double getBearing();        // Compass bearing from launch pad (0-360 deg)

    // Cambodia Local Date & Time (UTC+7)
    String getCambodiaTimestamp();
};

extern RocketGPS gps;

#endif