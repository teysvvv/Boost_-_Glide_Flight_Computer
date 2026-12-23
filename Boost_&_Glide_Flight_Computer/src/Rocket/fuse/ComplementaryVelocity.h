#pragma once
#include <math.h>

// Blends IMU acceleration with barometer velocity
namespace fc {

class Complementary {
public:
    void reset() { v_ = 0.0f; }

    // vBaro = NAN while the barometer has no valid velocity yet
    void update(float a, float dt, float vBaro) {
        v_ += a * dt;                                  // IMU prediction
        if (!isnan(vBaro)) {
            v_ = ALPHA * v_ + (1.0f - ALPHA) * vBaro;  // pull toward baro
        }
    }

    float velocity() const { return v_; }

private:
    static constexpr float ALPHA = 0.98f;   // tune
    float v_ = 0.0f;
};

}  // namespace fc
