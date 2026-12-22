// Rocket/Estimation/FrameRef.cpp

#include "FrameRef.h"

#include <math.h>

namespace fc {

void RestCalibrator::begin(int n_samples, float still_max, float mag_tol) {
    n_target_  = n_samples;
    still_max_ = still_max;
    mag_tol_   = mag_tol;
    count_     = 0;
    sum_f_  = Vec3();
    sum_f2_ = Vec3();
    sum_g_  = Vec3();
}

void RestCalibrator::add(const Vec3& f_b, const Mat3& R_gb) {
    if (done()) {
        return;
    }

    sum_f_ = sum_f_ + f_b;

    sum_f2_.x += f_b.x * f_b.x;
    sum_f2_.y += f_b.y * f_b.y;
    sum_f2_.z += f_b.z * f_b.z;

    // g_g = -R_gb * f_b, computed per sample and averaged afterwards
    sum_g_ = sum_g_ - mat_vec(R_gb, f_b);

    ++count_;
}

RestResult RestCalibrator::result() const {
    RestResult r;           // starts invalid, all zeros
    if (count_ == 0) {
        return r;
    }

    const float n = static_cast<float>(count_);

    r.f_mean_b = sum_f_ * (1.0f / n);
    r.g_g      = sum_g_ * (1.0f / n);
    r.g_mag    = vec_norm(r.g_g);

    // variance = E[f^2] - (E[f])^2, per axis; clamp tiny negatives from rounding
    float vx = sum_f2_.x / n - r.f_mean_b.x * r.f_mean_b.x;
    float vy = sum_f2_.y / n - r.f_mean_b.y * r.f_mean_b.y;
    float vz = sum_f2_.z / n - r.f_mean_b.z * r.f_mean_b.z;
    if (vx < 0.0f) vx = 0.0f;
    if (vy < 0.0f) vy = 0.0f;
    if (vz < 0.0f) vz = 0.0f;

    float vmax = vx;
    if (vy > vmax) vmax = vy;
    if (vz > vmax) vmax = vz;
    r.spread = sqrtf(vmax);

    r.valid = done()
            && (r.spread <= still_max_)
            && (fabsf(r.g_mag - STD_GRAVITY) <= mag_tol_);

    return r;
}

}  // namespace fc