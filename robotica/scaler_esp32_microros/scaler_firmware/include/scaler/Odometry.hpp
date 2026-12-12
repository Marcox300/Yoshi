#pragma once
#include "scaler/Types.hpp"

namespace scaler {

// Avance = media del giro de las dos manivelas x metros/vuelta; rumbo de la IMU.
class Odometry {
public:
    void update(float crankL, float crankR, float yaw, float dt);
    const Pose2D& pose() const { return pose_; }
    float speed() const { return speed_; }     // m/s

private:
    Pose2D pose_;
    float pL_ = 0, pR_ = 0, speed_ = 0;
    bool init_ = false;
};

}  // namespace scaler
