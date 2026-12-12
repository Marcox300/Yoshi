#include "scaler/Odometry.hpp"
#include <cmath>
#include "scaler/config.hpp"

namespace scaler {

void Odometry::update(float qL, float qR, float yaw, float dt)
{
    if (!init_) { pL_ = qL; pR_ = qR; init_ = true; }
    float ds = 0.5f * ((qL - pL_) + (qR - pR_)) / 6.2831853f * cfg::DIST_PER_CRANK_REV_M;
    pL_ = qL;
    pR_ = qR;
    pose_.yaw = yaw;
    pose_.x += ds * std::cos(yaw);
    pose_.y += ds * std::sin(yaw);
    speed_ = dt > 0 ? ds / dt : 0.0f;
}

}  // namespace scaler
