#pragma once
#include "yoshi/AttitudeEstimator.hpp"
#include "yoshi/DriveTrain.hpp"
#include "yoshi/JumpMechanism.hpp"
#include "yoshi/ObstacleDetector.hpp"
#include "yoshi/RobotState.hpp"
#include "yoshi/config.hpp"

namespace yoshi {

// FSM autonoma (20 Hz). Tras encender sale de IDLE sola (AUTO_START); despues espera el boton de inicio.
//  INIT -> IDLE -> APPROACH <-> AVOID -> ALIGN -> SCAN -> PARK -> ARM -> FIRE -> FLIGHT -> LAND_CHECK -> REWIND -> DONE
//  SCAN gira a los lados: si lo que ve no es un muro plano (escalera) -> SIDESTEP -> APPROACH.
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
    bool turnToYaw(float target);                            // giro en sitio; true = en rumbo
    bool scanMatches(float a, const ObstacleInfo& ob) const;  // coherente con un muro plano, girado 'a' rad
    void updateAlign(bool entry, const ObstacleInfo& ob);
    void startSidestep(float heading, int dir);               // rodear (o ERROR si ya van MAX_SIDESTEPS)
    void updateScan(bool entry, const ObstacleInfo& ob);
    void updateSidestep(bool entry, float dt, const ObstacleInfo& ob, const Pose2D& pose);
    DriveTrain& drive_;
    JumpMechanism& jump_;
    AttitudeEstimator& att_;
    ObstacleDetector& obs_;
    RobotState& state_;
    MissionState st_ = MissionState::INIT;
    bool pressReq_ = false, entry_ = true, stairsExpected_ = true, impactCleared_ = false;
    float t_ = 0, t2_ = 0, headingRef_ = 0;
    int stable_ = 0, clearCnt_ = 0, lost_ = 0, turnDir_ = 1, phase_ = 0;
    // SCAN / SIDESTEP
    float scanYaw_ = 0, scanM0_ = 0, scanM_[2] = {0, 0}, sideHeading_ = 0, sideX0_ = 0, sideY0_ = 0;
    int settle_ = 0, sidesteps_ = 0, sideDir_ = 1;
    bool scanOk_ = true;
    bool autoStart_ = cfg::AUTO_START;                       // se consume al primer arranque
    // ALIGN: rumbo estimado de la normal de la pared (yaw IMU - angulo ToF), promediado
    float wallYaw_ = 0;
    bool wallYawOk_ = false, wallYawGuess_ = false;   // guess: rumbo de APPROACH (izquierdo ignorado)
    int split_ = 0, logCnt_ = 0;
};

}  // namespace yoshi
