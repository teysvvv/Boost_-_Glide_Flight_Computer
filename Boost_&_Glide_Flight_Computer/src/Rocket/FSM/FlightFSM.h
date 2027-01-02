#pragma once
#include <stdint.h>

// Flight state machine. No Arduino calls, so it can be tested on a PC.
namespace fc {

enum class FlightState : uint8_t {
    PreFlight, StandBy, Armed, LiftOff, Coast, Apogee, ChuteDrop, Land
};

struct FsmInput {
    uint32_t t_ms;       // millis()
    bool     sensorsOk;  // sensors and logger started
    bool     pinPulled;  // true = arm pin removed
    float    h;          // height, m, UP positive
    float    v;          // vertical velocity, m/s, UP positive
    float    a;          // vertical acceleration, gravity removed, m/s^2, UP positive
};

// True once a condition has held without a break for hold_ms
class Hold {
public:
    bool check(bool cond, uint32_t now, uint32_t hold_ms) {
        if (!cond) { active_ = false; return false; }
        if (!active_) { active_ = true; start_ = now; }
        return now - start_ >= hold_ms;
    }
    void reset() { active_ = false; }
private:
    bool     active_ = false;
    uint32_t start_  = 0;
};

class FlightFSM {
public:
    // ---- thresholds: tune these ----
    static constexpr float    LAUNCH_ACC    = 19.62f;  // 2 g
    static constexpr float    LAUNCH_HEIGHT = 10.0f;   // m above the pad
    static constexpr float    COAST_ACC     = -8.0f;   // m/s^2
    static constexpr float    APOGEE_VEL    = 5.0f;    // m/s
    static constexpr float    LAND_VEL      = 1.0f;    // m/s
    static constexpr float    LAND_BAND     = 3.0f;    // m
    static constexpr uint32_t APOGEE_LOCKOUT_MS = 7000;   // after lift-off; sim burnout is 6.06 s
    static constexpr uint32_t BACKUP_DEPLOY_MS  = 20000;  // PLACEHOLDER: sim time to apogee + margin

    void update(const FsmInput& in);

    FlightState state() const { return state_; }
    const char* name() const;

    // true from Armed until Land
    bool logging() const {
        return state_ >= FlightState::Armed && state_ < FlightState::Land;
    }
    // true exactly once, when the chute must fire
    bool takeDeployRequest() {
        const bool r = deploy_;
        deploy_ = false;
        return r;
    }

private:
    void go(FlightState s, uint32_t now);

    FlightState state_ = FlightState::PreFlight;
    uint32_t entered_ms_ = 0;
    uint32_t liftoff_ms_ = 0;
    float    h_pad_      = 0.0f;   // z_off
    float    h_ref_      = 0.0f;   // for landing detection
    bool     pinSeenIn_  = false;
    bool     deploy_     = false;
    Hold     hold_;
};

}  // namespace fc