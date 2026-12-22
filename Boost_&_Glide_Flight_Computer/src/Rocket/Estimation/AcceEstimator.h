#pragma once

#include "../../common/types.h"
#include "../../common/math3d.h"

namespace fc {

class AccelEstimator {
public:
    // g_g: gravity in the global frame, m/s^2 (points down)
    void init(const Vec3& g_g) { g_g_ = g_g; }

    // a_b: measured body acceleration, m/s^2
    Vec3 update(const Vec3& a_b, const Mat3& R_gb) const;

private:
    Vec3 g_g_;
};

}  // namespace fc