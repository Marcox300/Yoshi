#pragma once
#include "scaler/Types.hpp"

namespace scaler {

// Filtro complementario roll/pitch (gyro + acelerometro), yaw por integracion del gyro (deriva).
class AttitudeEstimator {
public:
    void update(const ImuSample& s, float dt);
    float roll() const { return roll_; }     // rad
    float pitch() const { return pitch_; }
    float yaw() const { return yaw_; }
    float tilt() const;                      // inclinacion respecto a la vertical, rad
    float accelMag() const { return mag_; }  // g
    bool freeFall() const { return mag_ < 0.35f; }
    bool impact() const { return impact_; }  // pico de aceleracion (aterrizaje); se mantiene hasta clearImpact()
    void clearImpact() { impact_ = false; }
    const ImuSample& last() const { return last_; }

private:
    float roll_ = 0, pitch_ = 0, yaw_ = 0, mag_ = 1;
    bool init_ = false, impact_ = false;
    ImuSample last_;
};

}  // namespace scaler
