#ifndef GPS_H
#define GPS_H

#include <Arduino.h>
#include <TinyGPSPlus.h>
#include "config.h"

class RocketGPS {
  private:
    TinyGPSPlus tinyGps;
    HardwareSerial* serialPort = nullptr;
    bool homeSaved = false;
    double homeLat = 0.0;
    double homeLon = 0.0;
    double homeAlt = 0.0;
    double maxAlt  = 0.0;
    const double EARTH_RADIUS = 6371000.0; // mean Earth radius in meters

    // Sim mode data
    bool    simMode  = false;
    bool    simValid = false;
    double  simLat = 0, simLon = 0, simAlt = 0;
    uint8_t simSats = 0;
    double  simHdop = 99.0;

    // Current position: simulated or real depending on simMode
    double curLat();
    double curLon();
    double curAlt();

  public:
    void begin(HardwareSerial& port, uint32_t baud);
    void update();

    // Sim mode
    void setSimMode(bool enable);
    bool isSimMode() const { return simMode; }
    void setSimData(double lat, double lon, double alt,
                    uint8_t sats = 10, double hdop = 1.0);
    void setSimPosition(double x, double y, double z);

    bool hasValidFix();
    void saveHome();
    bool hasHome() const { return homeSaved; }

    // Raw GPS getters (follow sim mode)
    double getLat()     { return curLat(); }
    double getLon()     { return curLon(); }
    double getAlt()     { return curAlt(); }
    int getNumSats()    { return simMode ? simSats : tinyGps.satellites.value(); }
    double getHDOP()    { return simMode ? simHdop : tinyGps.hdop.hdop(); }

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