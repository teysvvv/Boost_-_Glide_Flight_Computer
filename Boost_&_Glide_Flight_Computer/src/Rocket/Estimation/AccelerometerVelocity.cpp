#include "AccelerometerVelocity.h"

namespace fc {

void AccelerometerVelocity::update(const Vec3& a_g, float dt) {
    if (dt <= 0.0f || dt > 0.2f) {
        have_prev_ = false;        // bad timestamp: skip, and don't average across the gap
        return;
    }
    if (have_prev_) {
        v_ = v_ + (a_prev_ + a_g) * (0.5f * dt);   // trapezoid
    } else {
        v_ = v_ + a_g * dt;
    }
    a_prev_ = a_g;
    have_prev_ = true;
}

}  // namespace fc