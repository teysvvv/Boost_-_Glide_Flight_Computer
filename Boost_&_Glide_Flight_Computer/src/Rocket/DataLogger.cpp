#include "DataLogger.h"
#include "config.h"

DataLogger dataLogger;   // the object that "extern" in the header promises

DataLogger::DataLogger() : initialized(false) {}

DataLoggerError DataLogger::init() {
    SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);

    if (!SD.begin(SD_CS_PIN)) {
        return DataLoggerError::SD_INIT_FAILED;
    }

    char filename[24];
    int n = 0;
    do {
        n++;
        snprintf(filename, sizeof(filename), "/strike_%03d.csv", n);
    } while (SD.exists(filename) && n < 999);

    dataFile = SD.open(filename, FILE_WRITE);
    if (!dataFile) {
        Serial.print("Failed to open ");
        Serial.println(filename);
        return DataLoggerError::FILE_OPEN_FAILED;
    }

    Serial.print("Logging to ");
    Serial.println(filename);

    writeHeader();
    initialized = true;
    return DataLoggerError::NO_ERROR;
}

void DataLogger::writeHeader() {
    dataFile.println("Timestamp,"
                    "HighG_ax,HighG_ay,HighG_az,"
                    "LowG_ax,LowG_ay,LowG_az,"
                    "LowG_gx,LowG_gy,LowG_gz,"
                    "LowG_mx,LowG_my,LowG_mz,"
                    "LowG_roll,LowG_pitch,LowG_yaw,"
                    "AgLow_x,AgLow_y,AgLow_z,"
                    "AgHigh_x,AgHigh_y,AgHigh_z,"
                    "VLow_x,VLow_y,VLow_z,"
                    "VHigh_x,VHigh_y,VHigh_z,"
                    "VBaro,"
                    "KF_H,KF_V,UseHigh,"
                    "Pressure,Temperature,Altitude,"
                    "GPS_Lat,GPS_Lon,GPS_Alt,GPS_Sats,GPS_HDOP,"
                    "GPS_PosX,GPS_PosY,GPS_PosZ,GPS_Bearing,GPS_MaxZ,GPS_GroundDistance,GPS_Timestamp");
}

void DataLogger::flush() {
    if (!initialized) return;
    dataFile.flush();
}

DataLoggerError DataLogger::logData(const LogRecord& rec) {
    if (!initialized) return DataLoggerError::NOT_INITIALIZED;

    size_t written = dataFile.printf("%lu,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,%.3f,%.3f,"
                                    "%.3f,"
                                    "%.3f,%.3f,%d,"
                                    "%.2f,%.2f,%.2f,"
                                    "%.6f,%.6f,%.1f,%d,%.1f,"
                                    "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%s\n",
                                    rec.timestamp,
                                    rec.highG_ax, rec.highG_ay, rec.highG_az,
                                    rec.lowG_ax, rec.lowG_ay, rec.lowG_az,
                                    rec.lowG_gx, rec.lowG_gy, rec.lowG_gz,
                                    rec.lowG_mx, rec.lowG_my, rec.lowG_mz,
                                    rec.lowG_roll, rec.lowG_pitch, rec.lowG_yaw,
                                    rec.agLow_x, rec.agLow_y, rec.agLow_z,
                                    rec.agHigh_x, rec.agHigh_y, rec.agHigh_z,
                                    rec.vLow_x, rec.vLow_y, rec.vLow_z,
                                    rec.vHigh_x, rec.vHigh_y, rec.vHigh_z,
                                    rec.vBaro,
                                    rec.kf_h, rec.kf_v, rec.use_high,
                                    rec.pressure, rec.temperature, rec.altitude,
                                    rec.gps_lat, rec.gps_lon, rec.gps_alt, rec.gps_sats, rec.gps_hdop,
                                    rec.gps_pos_x, rec.gps_pos_y, rec.gps_pos_z, rec.gps_bearing, rec.gps_max_z, rec.gps_ground_distance, rec.gps_timestamp);
    if (written == 0) return DataLoggerError::WRITE_FAILED;
    return DataLoggerError::NO_ERROR;
}
