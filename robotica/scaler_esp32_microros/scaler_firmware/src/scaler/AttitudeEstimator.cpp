#include "scaler/AttitudeEstimator.hpp"
#include <cmath>
#include "scaler/config.hpp"

namespace scaler {

static constexpr float DEG2RAD = 0.01745329252f;

void AttitudeEstimator::update(const ImuSample& s, float dt)
{
    last_ = s;
    mag_ = std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    float rollAcc = std::atan2(s.ay, s.az);
    float pitchAcc = std::atan2(-s.ax, std::sqrt(s.ay * s.ay + s.az * s.az));
    if (!init_) {
        roll_ = rollAcc;
        pitch_ = pitchAcc;
        init_ = true;
    } else {
        // solo se fia del acelerometro cuando mide ~1 g (si no, esta acelerando o en vuelo)
        float a = std::fabs(mag_ - 1.0f) < 0.3f ? cfg::COMP_ALPHA : 1.0f;
        roll_ = a * (roll_ + s.gx * DEG2RAD * dt) + (1.0f - a) * rollAcc;
        pitch_ = a * (pitch_ + s.gy * DEG2RAD * dt) + (1.0f - a) * pitchAcc;
    }
    yaw_ += s.gz * DEG2RAD * dt;
    if (mag_ > cfg::IMPACT_G) impact_ = true;
}

float AttitudeEstimator::tilt() const
{
    float c = std::cos(roll_) * std::cos(pitch_);
    return std::acos(std::fmax(-1.0f, std::fmin(1.0f, c)));
}

}  // namespace scaler
