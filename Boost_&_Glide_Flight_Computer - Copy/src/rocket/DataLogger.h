#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
enum class DataLoggerError {
    NO_ERROR,
    SD_INIT_FAILED,
    FILE_OPEN_FAILED,
    NOT_INITIALIZED,
    WRITE_FAILED,
};

struct LogRecord {
    unsigned long timestamp;
    float highG_ax, highG_ay, highG_az;
    float lowG_ax, lowG_ay, lowG_az;
    float lowG_gx, lowG_gy, lowG_gz;
    float lowG_mx, lowG_my, lowG_mz;
    float lowG_qw, lowG_qx, lowG_qy, lowG_qz;
    float lowG_roll, lowG_pitch, lowG_yaw;
    float pressure, temperature, altitude;
    float gps_lat, gps_lon, gps_alt, gps_sats, gps_hdop, gps_pos_x, gps_pos_y, gps_pos_z, gps_bearing, gps_max_z, gps_ground_distance;
    char gps_timestamp[20];
};

class DataLogger {
public:
    DataLogger();
    DataLoggerError init();
    DataLoggerError logData(const LogRecord& rec);
    void flush();

private:
    File dataFile;
    bool initialized;
    char filename[24];
    void writeHeader();
};

extern DataLogger dataLogger;  // defined in DataLogger.cpp