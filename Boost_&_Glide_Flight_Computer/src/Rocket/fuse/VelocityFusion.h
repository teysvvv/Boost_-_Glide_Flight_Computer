#pragma once
#include "KalmanVelocity.h"
#include "ComplementaryVelocity.h"

// Runs both filters on the same data so they can be compared
namespace fc {

class VelocityFusion {
public:
    void reset();
    void predict(float a, float dt, float vBaro);   // every loop
    void correct(float baroAlt);                    // good baro reading only

    float kalmanH() const { return kalman_.height(); }
    float kalmanV() const { return kalman_.velocity(); }
    float compV() const   { return comp_.velocity(); }

private:
    KalmanVelocity kalman_;
    Complementary  comp_;
};

}  // namespace fc
