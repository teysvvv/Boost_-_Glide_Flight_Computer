# Boost and Glide

Flight computer for a rocket, built for our lab. It runs the flight as a **state machine**: it reads the onboard sensors, moves through each flight phase.
- **Boost_&_Glide_Flight_Computer** is the main file for all the src
- **Boost_&_Glide_Flight_Computer - Copy** include `SIM_MODE` replaces the real sensors with fake data so the flight code can be tested without hardware.

---

## Features

- Reads three sensors on a shared I2C bus: IMU and barometer
- Logs all sensor data to a CSV file on an SD card (new file on every boot)
- Modular C++ classes, one per sensor, with the same `init()` / `update()` / getters structure
- Apogee detection to deploy the parachute, driven by a flight state machine
- `SIM_MODE` in side file STRIKE_Flight_Computer fake-sensor switch for testing the flight code without hardware

## Hardware
- | Microcontroller | ESP32-S3 board | Main flight computer |
- | High-g IMU ("IMU1") | ADXL375 (±200 g) | Measures the rocket's high accelerations |
- | 9-axis IMU ("IMU2") | BNO055 (±16 g) | Orientation and low-g motion |
- | Barometer | BME280 | Pressure, temperature, altitude |
- | GPS | GY-GPS6MV2 | Latitude, longitude, altitude, number of satellites, HDOP (fix quality) and UTC date and time |
- | Storage | SD card module | Data logging |
- | Radio | SX1278 LoRa module | Telemetry (in development) |

> The ±16 g BNO055 alone is not enough for the rocket's accelerations, which is why the ADXL375 is included and both IMUs are compared.
>
> Development and bench testing are currently done on a classic ESP32 dev module. The target board is the ESP32-S3.

## Wiring

| Bus / Device | Pins |
|---|---|
| I2C (ADXL375, BNO055, BME280) | SDA = GPIO9, SCL = GPIO8 |
| SD card | GPIO10-13 |
| GPS | GPIO17 / GPIO18 |

All pin definitions are in `config.h`. The schematic is drawn in KiCad.

## Project Structure

```
Boost_-_Glide_Flight_Computer/
├── README.md
└── Boost_&_Glide_Flight_Computer/       # PlatformIO project
    ├── platformio.ini
    ├── include/
    ├── lib/
    ├── test/
    └── src/
        ├── common/                      # Shared math and types
        │   ├── math3d.cpp / .h
        │   └── types.h
        ├── ground/                      # Ground station (planned)
        │   └── ground.md
        └── Rocket/                      # Flight computer
            ├── main.cpp
            ├── config.h                 # Pins and settings
            ├── DataLogger.cpp / .h
            ├── Estimation/
            │   ├── AcceEstimator.cpp / .h
            │   ├── AccelerometerVelocity.cpp / .h
            │   ├── BaroVelocity.cpp / .h
            │   └── FrameRef.cpp / .h
            ├── fuse/                    # Sensor fusion
            │   ├── KalmanVelocity.h
            │   ├── ComplementaryVelocity.h
            │   ├── VelocityFusion.cpp / .h
            │   └── fused.md
            └── sensors/
                ├── barometer.cpp / .h
                ├── GPS.cpp / .h
                ├── HighG.cpp / .h
                └── LowG.cpp / .h
```

## Software Design

Built with **VS Code + PlatformIO + Arduino IDE** (Arduino framework, C++).

- **One class per sensor**, each with a `.h` / `.cpp` pair: `HighG` (ADXL375), `LowG` (BNO055, 9 axes as separate floats) and `Barometer` (BME280, with `getPressure()`, `getTemperature()` and `getAltitude()`).
- **`init()` returns an error** if a sensor is not connected, and `main.cpp` checks the result.
- **`Wire.begin()` is called in `main.cpp`**, with the shared I2C pins defined in `config.h`.
- **`DataLogger`** is kept separate from the sensor code. `main.cpp` fills a `LogRecord` struct each loop and passes it to `logData()`, so the logger does not include any sensor headers.

## Data Logging

- Data is saved as `.csv` on the SD card.
- A new file `/strike_NNN.csv` is created on every boot, starting with a header row.
- `DataLogger::init()` returns a `DataLoggerError` enum, and `main.cpp` checks for `NO_ERROR`.
- Data is flushed to the card about once per second.
- Uses the ESP32 built-in SD library.

## Build and Flash

1. Install [VS Code](https://code.visualstudio.com/) and the [PlatformIO extension](https://platformio.org/install/ide?install=vscode).
2. Clone the repository:
   ```bash
   git clone <repository-url>
   cd STRIKE_Flight_Computer
   ```
3. Open the folder in VS Code and let PlatformIO install the dependencies.
4. Connect the board over USB, then build and upload:
   ```bash
   pio run --target upload
   ```
5. Open the serial monitor:
   ```bash
   pio device monitor
   ```



