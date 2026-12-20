#pragma once

#include "../../common/types.h"
#include "../../common/math3d.h"

namespace fc {

struct EstimatorOutput {
    Vec3  a_g;        // global acceleration this step, m/s^2
    Vec3  v_g;        // global velocity after this step, m/s
    Vec3  v_b;        // body-frame velocity used this step (from previous v_g)
    float check_err;  // | a_g(Option A) - a_g(Option B) |, should be ~0

    EstimatorOutput() : a_g(), v_g(), v_b(), check_err(0.0f) {}
};

class VelocityEstimator {
public:
    // g_g: gravity in the global frame (hardcoded for now, later from
    // RestCalibrator). Also resets the velocity to zero.
    void init(const Vec3& g_g);

    void reset_velocity() { v_g_ = Vec3(); }

    // One step. Does nothing (returns the current state) if dt <= 0.
    EstimatorOutput update(const Vec3& f_b, const Vec3& w_b,
                            const Mat3& R_gb, float dt);

    const Vec3& velocity() const { return v_g_; }

private:
    Vec3 g_g_;   // gravity, global frame
    Vec3 v_g_;   // velocity, global frame
};

}  // namespace fc