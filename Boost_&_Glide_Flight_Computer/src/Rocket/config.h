#pragma once
#include <Arduino.h>

constexpr int SD_SCK_PIN  = 14;
constexpr int SD_MOSI_PIN = 13;
constexpr int SD_MISO_PIN = 34;
constexpr int SD_CS_PIN   = 27;
constexpr int I2C_PIN_SDA = 32;
constexpr int I2C_PIN_SCL = 33;
constexpr uint32_t I2C_CLOCK_HZ = 400000;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr int PYRO_PIN = 1;    // your schematic
#else
constexpr int PYRO_PIN = 25;   // bench ESP32: GPIO1 is serial TX there
#endif
constexpr int ARM_PIN = 26;    // bench value; pick a free S3 pin later
constexpr uint32_t PYRO_PULSE_MS = 1000;
//lora
constexpr int LORA_SCK_PIN  = 19;
constexpr int LORA_MISO_PIN = 18;
constexpr int LORA_MOSI_PIN = 23;
constexpr int LORA_NSS_PIN  = 5;
constexpr int LORA_RST_PIN  = 25;
constexpr int LORA_DIO0_PIN = 26;
constexpr long LORA_FREQ_HZ = 433E6;
//gps
#define USE_GPS
#define GPS_SERIAL          Serial2
#define GPS_BAUD            115200
#define GPS_RX_PIN          16      // Connect to NEO-8M TX
#define GPS_TX_PIN            17      // Connect to NEO-8M RX
#define GPS_MIN_SATS        6       // Minimum satellites to lock launch pad
#define GPS_HDOP_MAX        2.0     // Maximum HDOP for valid fix
#define CAMBODIA_TZ_OFFSET  7       // Indochina Time (ICT, UTC+7)
