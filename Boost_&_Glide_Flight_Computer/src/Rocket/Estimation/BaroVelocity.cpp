#include "BaroVelocity.h"

namespace fc {

static const float MIN_DT = 0.02f;           // seconds between accepted samples

float BaroVelocity::update(float h, float t) {
    // too soon after the last sample: probably the same reading again
    if (last_t_ >= 0.0f && (t - last_t_) < MIN_DT) return v_;
    last_t_ = t;

    t_[head_] = t;
    h_[head_] = h;
    head_ = (head_ + 1) % N;
    if (count_ < N) count_++;
    if (count_ < N) return v_;               // window not full yet

    // times relative to the newest sample keep the numbers small,
    // which matters for float precision
    float st = 0.0f, sh = 0.0f;
    for (int i = 0; i < N; i++) {
        st += t_[i] - t;
        sh += h_[i];
    }
    const float tm = st / N;
    const float hm = sh / N;

    float num = 0.0f, den = 0.0f;
    for (int i = 0; i < N; i++) {
        const float dt = (t_[i] - t) - tm;
        num += dt * (h_[i] - hm);
        den += dt * dt;
    }
    if (den > 1e-9f) v_ = num / den;
    return v_;
}

}  // namespace fc