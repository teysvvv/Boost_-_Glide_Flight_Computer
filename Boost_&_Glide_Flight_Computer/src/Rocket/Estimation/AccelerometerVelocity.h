#pragma once

#include "../../common/types.h"
#include "../../common/math3d.h"

namespace fc {

class AccelerometerVelocity {
public:
    void reset() { v_ = Vec3(); a_prev_ = Vec3(); have_prev_ = false; }

    // a_g: global acceleration (m/s^2), dt: seconds since the previous call
    void update(const Vec3& a_g, float dt);

    const Vec3& velocity() const { return v_; }

private:
    Vec3 v_;
    Vec3 a_prev_;
    bool have_prev_ = false;
};

}  // namespace fc