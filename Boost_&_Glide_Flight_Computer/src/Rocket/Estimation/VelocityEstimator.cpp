// Rocket/Estimation/VelocityEstimator.cpp

#include "VelocityEstimator.h"

namespace fc {

void VelocityEstimator::init(const Vec3& g_g) {
    g_g_ = g_g;
    v_g_ = Vec3();
}

EstimatorOutput VelocityEstimator::update(const Vec3& f_b, const Vec3& w_b,
                                            const Mat3& R_gb, float dt) {
    EstimatorOutput out;
    out.v_g = v_g_;

    if (dt <= 0.0f) {
        return out;   // bad timestamp: keep the state, do not integrate
    }

    // Step 1: R_gb (body -> global) is given. R^T is its inverse because a
    // rotation matrix is orthogonal.
    const Mat3 R_bg = transpose(R_gb);

    // Step 2: velocity in the body frame, from the PREVIOUS global velocity.
    //         (the feedback box in the diagram)
    const Vec3 v_b = mat_vec(R_bg, v_g_);

    // Step 3: gravity in the body frame (the sensor lives in the body frame).
    const Vec3 g_b = mat_vec(R_bg, g_g_);

    // Step 4: true body-frame acceleration.
    //   The sensor reads  f_b = v_dot_b + w x v_b - g_b
    //   so                v_dot_b = f_b + g_b - w x v_b
    const Vec3 w_cross_vb = cross(w_b, v_b);
    const Vec3 v_dot_b    = f_b + g_b - w_cross_vb;

    // Step 5: global acceleration (the senior's formula):
    //   a_g = R (w x v_b) + R v_dot_b
    const Vec3 a_g = mat_vec(R_gb, w_cross_vb) + mat_vec(R_gb, v_dot_b);

    // Step 6: integrate.
    v_g_ = v_g_ + a_g * dt;

    // Cross-check with Option B: a_g = R f_b + g_g.
    // The w x v_b terms cancel algebraically, so the two must agree to
    // rounding error. A large value means a coding slip in steps 2-5.
    const Vec3 a_g_B = mat_vec(R_gb, f_b) + g_g_;

    out.a_g       = a_g;
    out.v_g       = v_g_;
    out.v_b       = v_b;
    out.check_err = vec_norm(a_g - a_g_B);
    return out;
}

}  // namespace fc