#pragma once
#include <Arduino.h>

constexpr int SD_SCK_PIN  = 14;
constexpr int SD_MOSI_PIN = 13;
constexpr int SD_MISO_PIN = 34;
constexpr int SD_CS_PIN   = 27;
constexpr int I2C_PIN_SDA = 32;
constexpr int I2C_PIN_SCL = 33;
constexpr uint32_t I2C_CLOCK_HZ = 400000;
#define SIM_MODE 1 
//gps
#define USE_GPS
#define GPS_SIM_MODE        1
#define GPS_SERIAL          Serial2
#define GPS_BAUD            115200
#define GPS_RX_PIN          16      // Connect to NEO-8M TX
#define GPS_TX_PIN          17      // Connect to NEO-8M RX
#define GPS_MIN_SATS        6       // Minimum satellites to lock launch pad
#define GPS_HDOP_MAX        2.0     // Maximum HDOP for valid fix
#define CAMBODIA_TZ_OFFSET  7       // Indochina Time (ICT, UTC+7)