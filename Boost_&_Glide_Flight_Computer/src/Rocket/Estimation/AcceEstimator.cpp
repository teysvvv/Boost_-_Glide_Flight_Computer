#include "AcceEstimator.h"

namespace fc {

Vec3 AccelEstimator::update(const Vec3& a_b, const Mat3& R_gb) const {
    return mat_vec(R_gb, a_b) + g_g_;
}

}  // namespace fc