#include "VelocityFusion.h"

namespace fc {

void VelocityFusion::reset() {
    kalman_.reset();
    comp_.reset();
}

void VelocityFusion::predict(float a, float dt, float vBaro) {
    kalman_.predict(a, dt);
    comp_.update(a, dt, vBaro);
}

void VelocityFusion::correct(float baroAlt) {
    kalman_.correct(baroAlt);
}

}  // namespace fc
