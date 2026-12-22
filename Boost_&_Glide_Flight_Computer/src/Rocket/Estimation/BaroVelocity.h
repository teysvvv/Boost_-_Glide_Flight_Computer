#pragma once

namespace fc {

class BaroVelocity {
public:
    static const int N = 16;                 // samples in the fit window

    void reset() { count_ = 0; head_ = 0; v_ = 0.0f; last_t_ = -1.0f; }

    // h: altitude in m, t: time in seconds. Returns the slope in m/s.
    float update(float h, float t);

    float velocity() const { return v_; }

private:
    float t_[N] = {0};
    float h_[N] = {0};
    int   count_  = 0;
    int   head_   = 0;
    float v_      = 0.0f;
    float last_t_ = -1.0f;
};

}  // namespace fc