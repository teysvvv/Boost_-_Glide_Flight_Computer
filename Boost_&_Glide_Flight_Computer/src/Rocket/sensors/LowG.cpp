#include "LowG.h"                      // match the file name exactly, with quotes

LowG lowG;

LowGError LowG::init() {

    if (!bno_.begin()) {
        return LowGError::CANNOT_CONNECT_BNO055;
    }
    return LowGError::NO_ERROR;
}

void LowG::update() {
    sensors_event_t accEvent, gyroEvent, magEvent, eulerEvent;
    bno_.getEvent(&accEvent,  Adafruit_BNO055::VECTOR_ACCELEROMETER);
    bno_.getEvent(&gyroEvent, Adafruit_BNO055::VECTOR_GYROSCOPE);
    bno_.getEvent(&magEvent,  Adafruit_BNO055::VECTOR_MAGNETOMETER);
    bno_.getEvent(&eulerEvent,  Adafruit_BNO055::VECTOR_EULER);

    ax = accEvent.acceleration.x / SENSORS_GRAVITY_STANDARD;   // m/s² to g
    ay = accEvent.acceleration.y / SENSORS_GRAVITY_STANDARD;
    az = accEvent.acceleration.z / SENSORS_GRAVITY_STANDARD;

    gx = gyroEvent.gyro.x * RAD_TO_DEG;                        // rad/s to deg/s
    gy = gyroEvent.gyro.y * RAD_TO_DEG;
    gz = gyroEvent.gyro.z * RAD_TO_DEG;

    mx = magEvent.magnetic.x;                                  // already uT
    my = magEvent.magnetic.y;
    mz = magEvent.magnetic.z;
    //switch the roll and yaw to match the orientation of the sensor on the board
    roll = eulerEvent.orientation.heading;        
    pitch = eulerEvent.orientation.pitch;
    yaw = eulerEvent.orientation.roll;
    imu::Quaternion q = bno_.getQuat();
            qw = q.w();
            qx = q.x();
            qy = q.y();
            qz = q.z();
    timestamp = micros();
}