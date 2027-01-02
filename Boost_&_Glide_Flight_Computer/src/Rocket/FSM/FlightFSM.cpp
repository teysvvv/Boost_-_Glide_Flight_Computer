#include "FlightFSM.h"
#include <math.h>

namespace fc {

void FlightFSM::go(FlightState s, uint32_t now) {
    state_ = s;
    entered_ms_ = now;
    hold_.reset();
    if (s == FlightState::Apogee) deploy_ = true;
}

void FlightFSM::update(const FsmInput& in) {
    const uint32_t now = in.t_ms;
    const float height = in.h - h_pad_;
    const uint32_t flightTime = now - liftoff_ms_;

    switch (state_) {
    case FlightState::PreFlight:
        if (in.sensorsOk) go(FlightState::StandBy, now);
        break;

    case FlightState::StandBy:
        // the pin must be seen inserted first, so booting with it out cannot arm
        if (!in.pinPulled) pinSeenIn_ = true;
        if (hold_.check(pinSeenIn_ && in.pinPulled, now, 1000)) {
            h_pad_ = in.h;
            go(FlightState::Armed, now);
        }
        break;

    case FlightState::Armed:
        if (!in.pinPulled) { go(FlightState::StandBy, now); break; }
        if (hold_.check(in.a > LAUNCH_ACC && height > LAUNCH_HEIGHT, now, 100)) {
            liftoff_ms_ = now;
            go(FlightState::LiftOff, now);
        }
        break;

    case FlightState::LiftOff:
        if (flightTime >= BACKUP_DEPLOY_MS) { go(FlightState::Apogee, now); break; }
        if (hold_.check(in.a < COAST_ACC, now, 200)) go(FlightState::Coast, now);
        break;

    case FlightState::Coast:
        if (flightTime >= BACKUP_DEPLOY_MS) { go(FlightState::Apogee, now); break; }
        if (hold_.check(flightTime >= APOGEE_LOCKOUT_MS && in.v < APOGEE_VEL, now, 200))
            go(FlightState::Apogee, now);
        break;

    case FlightState::Apogee:
        // v < 0 means falling; the 3 s limit stops a bad estimate holding us here
        if (in.v < 0.0f || now - entered_ms_ >= 3000) {
            h_ref_ = in.h;
            go(FlightState::ChuteDrop, now);
        }
        break;

    case FlightState::ChuteDrop: {
        const bool still = fabsf(in.v) < LAND_VEL && fabsf(in.h - h_ref_) < LAND_BAND;
        if (!still) h_ref_ = in.h;
        if (hold_.check(still, now, 5000)) go(FlightState::Land, now);
        break;
    }

    case FlightState::Land:
        break;
    }
}

const char* FlightFSM::name() const {
    static const char* const NAMES[] = {
        "PreFlight", "StandBy", "Armed", "LiftOff",
        "Coast", "Apogee", "ChuteDrop", "Land"};
    return NAMES[static_cast<uint8_t>(state_)];
}

}  // namespace fc