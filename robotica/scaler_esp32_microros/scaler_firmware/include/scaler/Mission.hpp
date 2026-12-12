#pragma once
#include "scaler/AttitudeEstimator.hpp"
#include "scaler/DriveTrain.hpp"
#include "scaler/JumpMechanism.hpp"
#include "scaler/ObstacleDetector.hpp"
#include "scaler/RobotState.hpp"

namespace scaler {

// FSM autonoma (20 Hz). Espera en IDLE hasta que se pulsa el boton de inicio.
//  INIT -> IDLE -> APPROACH <-> AVOID -> ALIGN -> PARK -> ARM -> FIRE -> FLIGHT -> LAND_CHECK -> REWIND -> DONE
// Cualquier fallo -> ERROR (motores en coast, servo sin disparar).
class Mission {
public:
    Mission(DriveTrain& d, JumpMechanism& j, AttitudeEstimator& a, ObstacleDetector& o, RobotState& s);
    // Boton: en IDLE inicia; en marcha para (ERROR); en DONE/ERROR reinicia (INIT).
    void buttonPressed() { pressReq_ = true; }
    void setStairsExpected(bool v) { stairsExpected_ = v; }   // false: un muro plano se esquiva
    void update(float dt);
    MissionState state() const { return st_; }

private:
    void go(MissionState s);
    DriveTrain& drive_;
    JumpMechanism& jump_;
    AttitudeEstimator& att_;
    ObstacleDetector& obs_;
    RobotState& state_;
    MissionState st_ = MissionState::INIT;
    bool pressReq_ = false, entry_ = true, stairsExpected_ = true, impactCleared_ = false;
    float t_ = 0, t2_ = 0, headingRef_ = 0;
    int stable_ = 0, clearCnt_ = 0, lost_ = 0, turnDir_ = 1, phase_ = 0;
};

}  // namespace scaler
