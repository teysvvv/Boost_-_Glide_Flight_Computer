#include "VelocityFusion.h"

namespace fc {

void VelocityFusion::reset(float h0) {
    kalman_.reset(h0);
}

void VelocityFusion::predict(float a, float dt) {
    kalman_.predict(a, dt);
}

void VelocityFusion::correct(float baroAlt) {
    kalman_.correct(baroAlt);
}

}  // namespace fc
