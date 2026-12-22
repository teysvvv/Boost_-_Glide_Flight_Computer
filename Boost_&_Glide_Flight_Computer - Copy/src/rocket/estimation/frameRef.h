#pragma once

#include "../../common/types.h"
#include "../../common/math3d.h"

namespace fc {

constexpr float STD_GRAVITY = 9.81f;   // m/s^2

struct RestResult {
    Vec3  g_g;        // gravity in the global frame, m/s^2
    Vec3  f_mean_b;   // average at-rest reading, body frame, m/s^2
    float g_mag;      // |g_g|, should be close to 9.81
    float spread;     // largest per-axis standard deviation of f_b, m/s^2
    bool  valid;      // enough samples AND still AND |g| sane

    RestResult() : g_g(), f_mean_b(), g_mag(0.0f), spread(0.0f), valid(false) {}
};

class RestCalibrator {
public:
    // n_samples: how many samples to average
    // still_max: largest allowed per-axis standard deviation (m/s^2);
    //            above this the rocket was probably moving
    // mag_tol:   largest allowed | |g_g| - 9.81 | (m/s^2);
    //            catches a wrong unit or an uncorrected sensor offset
    void begin(int n_samples, float still_max = 1.0f, float mag_tol = 0.5f);

    // Feed one at-rest sample. Extra samples after done() are ignored.
    void add(const Vec3& f_b, const Mat3& R_gb);
    bool done() const { return count_ >= n_target_; }

    RestResult result() const;

private:
    int   n_target_ = 0;
    int   count_    = 0;
    float still_max_ = 1.0f;
    float mag_tol_   = 0.5f;

    Vec3 sum_f_;    // sum of f_b
    Vec3 sum_f2_;   // sum of f_b squared, per axis (for the spread)
    Vec3 sum_g_;    // sum of -R_gb * f_b
};

}  // namespace fc