#include "yoshi/Mission.hpp"
#include <algorithm>
#include <cmath>
#include "esp_log.h"
#include "yoshi/config.hpp"

namespace yoshi {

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

bool Mission::turnToYaw(float target)
{
    float e = wrapPi(target - att_.yaw());
    if (std::fabs(e) < cfg::YAW_TOL_RAD) {
        drive_.stop();
        return true;
    }
    float w = std::clamp(cfg::YAW_TURN_KP * std::fabs(e), cfg::YAW_TURN_MIN, cfg::YAW_TURN_MAX);
    drive_.drive(0, e > 0 ? w : -w);
    return false;
}

static const char* ignoredTag(const ObstacleInfo& ob)
{
    if (ob.bothOk) return "";
    return cfg::TOF_TRUST_LEFT ? " (derecho ignorado)" : " (izquierdo ignorado)";
}

bool Mission::scanMatches(float a, const ObstacleInfo& ob) const
{
    float m = (scanM0_ + cfg::TOF_X_MM) / std::max(std::cos(a), 0.3f) - cfg::TOF_X_MM;
    float dl = 0.5f * cfg::TOF_SEPARATION_MM * std::tan(a);
    bool leftFits = std::fabs(ob.distLeft - (m + dl)) < cfg::SCAN_TOL_MM;
    bool rightFits = std::fabs(ob.distRight - (m - dl)) < cfg::SCAN_TOL_MM;
    if (!ob.bothOk) return cfg::TOF_TRUST_LEFT ? leftFits : rightFits;   // el ignorado no cuenta
    return leftFits && rightFits;
}

// Mide a +25, -25 y 0 grados. Las tres medidas deben encajar con un muro plano a la distancia inicial.
void Mission::updateScan(bool entry, const ObstacleInfo& ob)
{
    if (entry) {
        scanYaw_ = att_.yaw();
        scanM0_ = 0.5f * (ob.distLeft + ob.distRight);
        scanOk_ = true;
        phase_ = settle_ = 0;
    }
    if (t_ > cfg::SCAN_TIMEOUT_S) { go(MissionState::ERROR); return; }

    static constexpr float OFFSET[3] = {cfg::SCAN_ANGLE_RAD, -cfg::SCAN_ANGLE_RAD, 0.0f};
    if (!turnToYaw(scanYaw_ + OFFSET[phase_])) { settle_ = 0; return; }
    if (++settle_ < cfg::SCAN_SETTLE_CYCLES) return;
    settle_ = 0;

    float a = wrapPi(att_.yaw() - scanYaw_);
    bool ok = scanMatches(a, ob);
    ESP_LOGI(TAG, "SCAN %+.0f deg: L/R = %.0f/%.0f mm%s (m0 %.0f) %s", a * 57.29578f, ob.rawLeft, ob.rawRight,
             ignoredTag(ob),
             scanM0_, ok ? "encaja" : "NO encaja");
    if (!ok) scanOk_ = false;
    if (phase_ < 2) scanM_[phase_] = 0.5f * (ob.distLeft + ob.distRight);
    if (++phase_ < 3) return;

    if (scanOk_) go(MissionState::PARK);
    else startSidestep(scanYaw_, scanM_[0] >= scanM_[1] ? 1 : -1);   // hacia el lado mas libre (+1 = izquierda)
}

void Mission::startSidestep(float heading, int dir)
{
    if (++sidesteps_ > cfg::MAX_SIDESTEPS) {
        ESP_LOGE(TAG, "demasiados obstaculos");
        go(MissionState::ERROR);
        return;
    }
    sideHeading_ = heading;
    sideDir_ = dir;
    go(MissionState::SIDESTEP);
}

// Cuadrarse con el riser y ponerse a la distancia de salto, a la vez.
// La normal de la pared en el marco de la IMU (yaw - angulo ToF) no cambia al girar: se promedia solo
// cuando el robot gira despacio (el ToF llega ~70 ms tarde) y el giro se cierra con el yaw del giroscopio.
void Mission::updateAlign(bool entry, const ObstacleInfo& ob)
{
    if (entry) { drive_.holdPhase(true); stable_ = lost_ = split_ = 0; wallYawOk_ = wallYawGuess_ = false; }
    if (t_ > cfg::ALIGN_TIMEOUT_S) { go(MissionState::ERROR); return; }

    if (ob.minDist >= cfg::RISER_DETECT_MM) {                // ha perdido el riser
        if (++lost_ >= 20) go(MissionState::APPROACH);
        return;
    }
    lost_ = 0;
    // Un ToF ve la superficie y el otro mucho mas lejos: es un obstaculo estrecho, no la escalera.
    float split = ob.distLeft - ob.distRight;
    if (std::fabs(split) > cfg::ALIGN_SPLIT_MM) {
        drive_.stop();
        if (++split_ >= cfg::ALIGN_SPLIT_CYCLES) {
            ESP_LOGI(TAG, "ALIGN: obstaculo estrecho (L/R %.0f/%.0f mm)", ob.distLeft, ob.distRight);
            startSidestep(headingRef_, split > 0 ? 1 : -1);   // por el lado que se ve libre
        }
        return;
    }
    split_ = 0;

    float yaw = att_.yaw();
    if (ob.bothOk && std::fabs(att_.last().gz) < cfg::ALIGN_EST_MAX_RATE_DPS) {   // angulo solo con los dos ToF
        float meas = yaw - ob.angle;                         // + izq lejos -> la normal queda a la derecha
        wallYaw_ = (wallYawOk_ && !wallYawGuess_) ? wallYaw_ + cfg::ALIGN_EST_GAIN * wrapPi(meas - wallYaw_) : meas;
        wallYawOk_ = true;
        wallYawGuess_ = false;
    }
    if (!wallYawOk_) {
        if (ob.bothOk) { drive_.stop(); return; }                       // girando aun: espera a medir el angulo
        wallYaw_ = headingRef_;                                          // con un solo ToF: rumbo de APPROACH
        wallYawOk_ = wallYawGuess_ = true;                               // hasta la primera medida con los dos
    }

    float eYaw = wrapPi(wallYaw_ - yaw);
    float eGap = ob.gapMm - cfg::ALIGN_GAP_TARGET_MM;
    bool yawOk = std::fabs(eYaw) < cfg::ALIGN_ANGLE_TOL_RAD;
    bool gapOk = ob.gapMm >= cfg::FIRE_GAP_MIN_MM && ob.gapMm <= cfg::FIRE_GAP_MAX_MM;
    if (yawOk && gapOk) {
        drive_.stop();
        if (++stable_ >= cfg::ALIGN_STABLE_CYCLES) go(cfg::VERIFY_STAIRS ? MissionState::SCAN : MissionState::PARK);
        return;
    }
    stable_ = 0;
    float w = 0, v = 0;
    if (!yawOk) {
        w = std::clamp(cfg::YAW_TURN_KP * std::fabs(eYaw), cfg::YAW_TURN_MIN, cfg::YAW_TURN_MAX);
        if (eYaw < 0) w = -w;
    }
    if (!gapOk && std::fabs(eYaw) < 3.0f * cfg::ALIGN_ANGLE_TOL_RAD)   // avanza/retrocede solo casi de frente
        v = eGap > 0 ? cfg::SLOW : -cfg::SLOW;
    drive_.drive(v, w);
    if (++logCnt_ % 10 == 0)                                            // 2 Hz: por que sigue en ALIGN
        ESP_LOGI(TAG, "ALIGN L/R %.0f/%.0f mm%s gap %.0f (%.0f-%.0f) rumbo %+.1f deg (tol %.1f) v %.2f w %+.2f",
                 ob.rawLeft, ob.rawRight, ignoredTag(ob), ob.gapMm, cfg::FIRE_GAP_MIN_MM, cfg::FIRE_GAP_MAX_MM, eYaw * 57.29578f,
                 cfg::ALIGN_ANGLE_TOL_RAD * 57.29578f, v, w);
}

// Gira 90 grados, avanza SIDESTEP_DIST_M y recupera el rumbo original.
void Mission::updateSidestep(bool entry, float dt, const ObstacleInfo& ob, const Pose2D& pose)
{
    if (entry) {
        phase_ = settle_ = 0;
        t2_ = 0;
        drive_.holdPhase(true);
    }
    t2_ += dt;
    if (t2_ > cfg::SIDESTEP_PHASE_TIMEOUT_S) { go(MissionState::ERROR); return; }

    float sideYaw = sideHeading_ + sideDir_ * cfg::SIDESTEP_TURN_RAD;
    if (phase_ == 1) {                                   // avanzar de lado
        bool tooLong = t2_ > cfg::SIDESTEP_MAX_WALK_S;
        if (tooLong) ESP_LOGW(TAG, "SIDESTEP por tiempo: revisa la escala de los encoders");
        if (tooLong || ob.blocked || std::hypot(pose.x - sideX0_, pose.y - sideY0_) >= cfg::SIDESTEP_DIST_M) {
            drive_.stop();
            phase_ = 2;
            settle_ = 0;
            t2_ = 0;
        } else {
            drive_.drive(cfg::CRUISE, std::clamp(cfg::YAW_HOLD_KP * wrapPi(sideYaw - att_.yaw()),
                                                 -cfg::YAW_HOLD_MAX, cfg::YAW_HOLD_MAX));
        }
        return;
    }
    if (!turnToYaw(phase_ == 0 ? sideYaw : sideHeading_)) { settle_ = 0; return; }
    if (++settle_ < cfg::SIDESTEP_SETTLE_CYCLES) return;
    if (phase_ == 0) {
        phase_ = 1;
        t2_ = 0;
        sideX0_ = pose.x;
        sideY0_ = pose.y;
    } else {
        go(MissionState::APPROACH);
    }
}

void Mission::update(float dt)
{
    if (pressReq_) {
        pressReq_ = false;
        if (st_ == MissionState::IDLE) { autoStart_ = false; sidesteps_ = 0; go(MissionState::APPROACH); }
        else if (st_ == MissionState::DONE || st_ == MissionState::ERROR) go(MissionState::INIT);
        else if (st_ != MissionState::INIT) { ESP_LOGW(TAG, "parada por boton"); go(MissionState::ERROR); }
    }
    RobotData s = state_.get();
    ObstacleInfo ob = obs_.evaluate(s.tofL, s.tofR, s.tofSeq, drive_.moving());
    bool e = entry_;
    entry_ = false;
    t_ += dt;
    JumpState js = jump_.state();

    // En la entrada a INIT (reinicio desde ERROR) el lanzador puede seguir en FAULT: INIT lo recarga.
    if (st_ != MissionState::ERROR && !(st_ == MissionState::INIT && e) && js == JumpState::FAULT) {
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
            drive_.stop();                    // espera el boton (buttonPressed) o el arranque automatico
            if (autoStart_ && t_ >= cfg::AUTO_START_DELAY_S) {
                ESP_LOGI(TAG, "arranque automatico");
                autoStart_ = false;
                sidesteps_ = 0;
                go(MissionState::APPROACH);
            }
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
            updateAlign(e, ob);
            break;

        case MissionState::SCAN:
            updateScan(e, ob);
            break;

        case MissionState::SIDESTEP:
            updateSidestep(e, dt, ob, s.odom);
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

}  // namespace yoshi
