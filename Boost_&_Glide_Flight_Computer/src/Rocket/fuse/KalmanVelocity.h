#pragma once

namespace fc {

class KalmanVelocity {
public:
    void reset(float h0 = 0.0f) {
        //P00 VARIANCE OF HEIGHT
        //P11 VARIANCE OF VELOCITY
        h_ = h0; 
        v_ = 0.0f;
        P00_ = P11_ = 1.0f; //heigh and velocity variance might be off for 1m 
        P01_ = P10_ = 0.0f; //two errors tgt
    }

    // every loop: a = vertical global acceleration, up is positive
    void predict(float a, float dt) {
        // 1. move the estimate (h first, so it uses the old v)
        h_ += v_ * dt + 0.5f * a * dt * dt; // h = h + v*dt + 0.5*a*dt^2    
        v_ += a * dt; // v = v + a*dt

        // 2. grow the uncertainty
        const float dt2 = dt * dt;
        P00_ += dt * (P10_ + P01_) + dt2 * P11_ + ACC_VAR * dt2 * dt2 / 4;
        P01_ += dt * P11_ + ACC_VAR * dt2 * dt / 2;
        P10_ += dt * P11_ + ACC_VAR * dt2 * dt / 2;
        P11_ += ACC_VAR * dt2;
    }

    // only on a good barometer reading
    void correct(float baroAlt) {
        const float y  = baroAlt - h_;       // difference
        const float S  = P00_ + BARO_VAR;    // total uncertainty of y
        const float K0 = P00_ / S;           // gain for h
        const float K1 = P10_ / S;           // gain for v

        h_ += K0 * y;
        v_ += K1 * y;

        P11_ -= K1 * P01_;                   // this order keeps
        P10_ -= K1 * P00_;                   // the old values
        P01_ *= 1.0f - K0;                   // until they are used
        P00_ *= 1.0f - K0;
    }

    float height() const   { return h_; }
    float velocity() const { return v_; }

private:
    static constexpr float ACC_VAR  = 0.05f;  // tune
    static constexpr float BARO_VAR = 0.05f;  // tune

    float h_ = 0, v_ = 0;
    float P00_ = 1, P01_ = 0, P10_ = 0, P11_ = 1;
};

}  // namespace fc
