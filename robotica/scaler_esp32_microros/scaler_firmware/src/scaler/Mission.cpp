#include "scaler/Mission.hpp"
#include <algorithm>
#include <cmath>
#include "esp_log.h"
#include "scaler/config.hpp"

namespace scaler {

static const char* TAG = "mission";

static float wrapPi(float a)
{
    while (a > 3.14159265f) a -= 6.2831853f;
    while (a < -3.14159265f) a += 6.2831853f;
    return a;
}

Mission::Mission(DriveTrain& d, JumpMechanism& j, AttitudeEstimator& a, ObstacleDetector& o, RobotState& s)
    : drive_(d), jump_(j), att_(a), obs_(o), state_(s) {}

void Mission::go(MissionState s)
{
    ESP_LOGI(TAG, "%d -> %d", (int)st_, (int)s);
    st_ = s;
    t_ = 0;
    entry_ = true;
}

void Mission::update(float dt)
{
    if (pressReq_) {
        pressReq_ = false;
        if (st_ == MissionState::IDLE) go(MissionState::APPROACH);
        else if (st_ == MissionState::DONE || st_ == MissionState::ERROR) go(MissionState::INIT);
        else if (st_ != MissionState::INIT) { ESP_LOGW(TAG, "parada por boton"); go(MissionState::ERROR); }
    }
    RobotData s = state_.get();
    ObstacleInfo ob = obs_.evaluate(s.tofL, s.tofR);
    bool e = entry_;
    entry_ = false;
    t_ += dt;
    JumpState js = jump_.state();

    if (st_ != MissionState::ERROR && js == JumpState::FAULT) {
        ESP_LOGE(TAG, "fallo del lanzador");
        go(MissionState::ERROR);
        state_.modify([&](RobotData& d) { d.mission = st_; });
        return;
    }

    switch (st_) {
        case MissionState::INIT:
            if (e) {
                drive_.stop();
                if (!s.imuOk || (!s.tofLOk && !s.tofROk)) {
                    ESP_LOGE(TAG, "sensores no disponibles (imu=%d tofL=%d tofR=%d)", s.imuOk, s.tofLOk, s.tofROk);
                    go(MissionState::ERROR);
                    break;
                }
                jump_.requestLoad();          // asegura que el carro esta enganchado
            }
            if (js == JumpState::READY) go(MissionState::IDLE);
            break;

        case MissionState::IDLE:
            drive_.stop();                    // espera el boton (buttonPressed)
            break;

        case MissionState::APPROACH: {
            if (e) { headingRef_ = att_.yaw(); drive_.holdPhase(true); }
            if (ob.looksLikeRiser && stairsExpected_) { go(MissionState::ALIGN); break; }
            if (ob.blocked) { go(MissionState::AVOID); break; }
            float w = 0;
            if (cfg::USE_YAW_HOLD)
                w = std::clamp(cfg::YAW_HOLD_KP * wrapPi(headingRef_ - att_.yaw()), -cfg::YAW_HOLD_MAX, cfg::YAW_HOLD_MAX);
            drive_.drive(cfg::CRUISE, w);
            if (t_ > cfg::APPROACH_TIMEOUT_S) go(MissionState::ERROR);
            break;
        }

        case MissionState::AVOID:
            if (e) {
                turnDir_ = (ob.distLeft < ob.distRight) ? -1 : 1;   // +1 = giro a la izquierda: huye del lado cercano
                phase_ = 0;
                clearCnt_ = 0;
                t2_ = 0;
            }
            if (phase_ == 0) {                                       // girar en sitio hasta ver libre
                drive_.drive(0, turnDir_ * cfg::TURN);
                clearCnt_ = ob.blocked ? 0 : clearCnt_ + 1;
                if (t_ > cfg::AVOID_MIN_TURN_S && clearCnt_ >= 3) { phase_ = 1; t2_ = 0; }
                if (t_ > cfg::AVOID_TURN_TIMEOUT_S) go(MissionState::ERROR);
            } else {                                                 // avanzar un poco y retomar (nuevo rumbo)
                t2_ += dt;
                if (ob.blocked) { phase_ = 0; clearCnt_ = 0; t_ = 0; }
                else drive_.drive(cfg::CRUISE, 0);
                if (t2_ > cfg::AVOID_FWD_S) go(MissionState::APPROACH);
            }
            break;

        case MissionState::ALIGN:
            if (e) { drive_.holdPhase(true); stable_ = 0; lost_ = 0; }
            if (ob.minDist >= cfg::RISER_DETECT_MM) {                // ha perdido el riser
                if (++lost_ >= 20) { go(MissionState::APPROACH); break; }
            } else {
                lost_ = 0;
            }
            if (std::fabs(ob.angle) > cfg::ALIGN_ANGLE_TOL_RAD) {    // cuadrarse: gira hacia el lado cercano
                float w = std::clamp(3.0f * std::fabs(ob.angle), 0.3f, 0.5f);
                drive_.drive(0, ob.angle > 0 ? -w : w);              // + izq lejos -> girar a la derecha (w<0)
                stable_ = 0;
            } else if (ob.gapMm > cfg::FIRE_GAP_MAX_MM) {
                drive_.drive(cfg::SLOW, 0);
                stable_ = 0;
            } else if (ob.gapMm < cfg::FIRE_GAP_MIN_MM) {
                drive_.drive(-cfg::SLOW, 0);
                stable_ = 0;
            } else {
                drive_.stop();
                if (++stable_ >= cfg::ALIGN_STABLE_CYCLES) go(MissionState::PARK);
            }
            if (t_ > cfg::ALIGN_TIMEOUT_S) go(MissionState::ERROR);
            break;

        case MissionState::PARK:
            if (e) drive_.parkLegs();
            if (drive_.legsParked()) go(MissionState::ARM);
            else if (t_ > cfg::PARK_TIMEOUT_S) go(MissionState::ERROR);
            break;

        case MissionState::ARM:
            if (e && js != JumpState::READY) jump_.requestLoad();
            if (js == JumpState::READY) go(MissionState::FIRE);
            else if (t_ > cfg::ARM_TIMEOUT_S) go(MissionState::ERROR);
            break;

        case MissionState::FIRE:
            jump_.requestFire();
            go(MissionState::FLIGHT);
            break;

        case MissionState::FLIGHT:
            if (e) impactCleared_ = false;
            if (!impactCleared_ && t_ > 0.5f) { att_.clearImpact(); impactCleared_ = true; }  // ignora el propio disparo
            if ((impactCleared_ && att_.impact()) || t_ > cfg::FLIGHT_TIMEOUT_S) go(MissionState::LAND_CHECK);
            break;

        case MissionState::LAND_CHECK:
            if (e) jump_.notifyLanded();
            if (t_ > cfg::LAND_SETTLE_S) {
                float tiltDeg = att_.tilt() * 57.29578f;
                ESP_LOGI(TAG, "inclinacion al aterrizar: %.1f deg", tiltDeg);
                go(tiltDeg > cfg::LAND_MAX_TILT_DEG ? MissionState::ERROR : MissionState::REWIND);
            }
            break;

        case MissionState::REWIND:
            if (e) jump_.requestLoad();                              // tensar de nuevo; las patas siguen aparcadas
            if (js == JumpState::READY) go(MissionState::DONE);
            else if (t_ > cfg::REWIND_TIMEOUT_S) go(MissionState::ERROR);
            break;

        case MissionState::DONE:
            drive_.stop();
            break;

        case MissionState::ERROR:
            if (e) { drive_.stop(); jump_.abort(); }
            break;
    }
    state_.modify([&](RobotData& d) { d.mission = st_; });
}

}  // namespace scaler
