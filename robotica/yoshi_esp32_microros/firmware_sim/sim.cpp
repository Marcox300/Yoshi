// Simulacion en el PC del codigo real de yoshi_firmware (Mission, DriveTrain, Encoder, JumpMechanism, ...)
// contra stubs de ESP-IDF (stubs/) y un modelo sencillo del robot. El cuerpo del bucle de control es una copia de
// controlTask (src/tasks.cpp): si cambias esa funcion, cambia tambien el bucle de run().
// Uso: ./sim [filtro de escenario|all] [-v]   (DBG=1 ./sim ... imprime el estado cada 0.5 s)
#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>
#include <string>
#include <vector>
#include "yoshi/AttitudeEstimator.hpp"
#include "yoshi/DriveTrain.hpp"
#include "yoshi/Encoder.hpp"
#include "yoshi/JumpMechanism.hpp"
#include "yoshi/Led.hpp"
#include "yoshi/LimitSwitch.hpp"
#include "yoshi/Mission.hpp"
#include "yoshi/Motor.hpp"
#include "yoshi/ObstacleDetector.hpp"
#include "yoshi/Odometry.hpp"
#include "yoshi/RobotState.hpp"
#include "yoshi/Servo.hpp"
#include "yoshi/config.hpp"
#include "esp_timer.h"

double g_simT = 0;
bool g_quietLog = false;
int g_gpioLevel[40];
uint32_t g_ledcDuty[4];
static std::vector<SimPcnt*> g_pcnt;
SimPcnt* simPcntNew() { g_pcnt.push_back(new SimPcnt()); return g_pcnt.back(); }

using namespace yoshi;

struct Seg { double x0, y0, x1, y1; };

struct Robot {   // same members/order as include/yoshi/Robot.hpp, minus I2C/ROS
    Motor mL{cfg::N20L_PWM, cfg::N20L_IN1, cfg::N20L_IN2, cfg::CH_N20L, cfg::N20L_INVERT};
    Motor mR{cfg::N20R_PWM, cfg::N20R_IN1, cfg::N20R_IN2, cfg::CH_N20R, cfg::N20R_INVERT};
    Motor winch{cfg::WINCH_PWM, cfg::WINCH_IN1, cfg::WINCH_IN2, cfg::CH_WINCH, cfg::WINCH_INVERT};
    Encoder encL{cfg::ENC_L_A, cfg::ENC_L_B, cfg::ENC_TICKS_PER_CRANK_REV, cfg::ENC_L_INVERT};
    Encoder encR{cfg::ENC_R_A, cfg::ENC_R_B, cfg::ENC_TICKS_PER_CRANK_REV, cfg::ENC_R_INVERT};
    Servo servo{cfg::SERVO_PIN, cfg::CH_SERVO};
    LimitSwitch latch{cfg::LATCH_PIN, cfg::LATCH_ACTIVE_LOW, cfg::LATCH_INTERNAL_PULLUP};
    Led led{cfg::LED_PIN};
    LimitSwitch startBtn{cfg::START_PIN, true, true};
    bool autoMission = true;
    DriveTrain drive{mL, mR, encL, encR};
    JumpMechanism jump{winch, servo, latch};
    AttitudeEstimator att;
    ObstacleDetector obs;
    Odometry odom;
    RobotState state;
    Mission mission{drive, jump, att, obs, state};
};

// ------------------------------------------------------------------ plant
struct Plant {
    double x = 0, y = 0, th = 0;           // world, m / rad
    double qL = 0, qR = 0, wL = 0, wR = 0; // true crank angle / speed
    double lastFire = -1;
    std::vector<Seg> segs;
    std::mt19937 rng{1};
    double noiseMm = 3;
    bool measuredTof = false;   // reproduce los errores medidos en banco (inverso de las tablas de config.hpp)
    // ToF inclinado (tiltSide +1 izq, -1 der, 0 ninguno): a veces ve el suelo a floorMm, mas a menudo andando
    // (el chasis cabecea). El otro sensor da lecturas vacias con probabilidad dropProb.
    int tiltSide = 0;
    double floorMm = 0, floorStill = 0, floorMoving = 0, dropProb = 0;
    static constexpr double WMAX = 8.3, TRACK = 0.10;
    static inline double DEAD = 0.2;          // duty por debajo del cual el motor no mueve las patas (SIM_DEADBAND)
    double yawRate = 0;

    void step(double dt, float dutyL, float dutyR, bool flying)
    {
        auto target = [](float d) { return std::fabs(d) < DEAD ? 0.0 : d * WMAX; };   // NOLINT
        double a = dt / 0.03;
        wL += (target(dutyL) - wL) * a;
        wR += (target(dutyR) - wR) * a;
        if (flying) { wL = wR = 0; }
        double slot = 2 * M_PI / cfg::ENC_HOLES_PER_REV;
        auto pulses = [&](double q0, double q1) { return std::abs((long)std::floor(q1 / slot) - (long)std::floor(q0 / slot)); };
        double nL = qL + wL * dt, nR = qR + wR * dt;
        // single-channel ITR9608 + PCNT counting rising edges: every hole crossed adds +1, either direction
        for (auto* u : g_pcnt) {
            if (u->gpio == cfg::ENC_L_A) u->count += pulses(qL, nL);
            if (u->gpio == cfg::ENC_R_A) u->count += pulses(qR, nR);
        }
        qL = nL; qR = nR;
        double k = cfg::DIST_PER_CRANK_REV_M / (2 * M_PI);
        double vL = wL * k, vR = wR * k;
        yawRate = (vR - vL) / TRACK;
        th += yawRate * dt;
        x += 0.5 * (vL + vR) * std::cos(th) * dt;
        y += 0.5 * (vL + vR) * std::sin(th) * dt;
    }

    uint16_t tof(double side)   // side +1 = left sensor
    {
        double sx = x + cfg::TOF_X_MM / 1000 * std::cos(th) - side * cfg::TOF_SEPARATION_MM / 2000 * std::sin(th);
        double sy = y + cfg::TOF_X_MM / 1000 * std::sin(th) + side * cfg::TOF_SEPARATION_MM / 2000 * std::cos(th);
        double dx = std::cos(th), dy = std::sin(th), best = 1e9;
        for (auto& s : segs) {
            double ex = s.x1 - s.x0, ey = s.y1 - s.y0;
            double den = dx * ey - dy * ex;
            if (std::fabs(den) < 1e-9) continue;
            double t = ((s.x0 - sx) * ey - (s.y0 - sy) * ex) / den;
            double u = ((s.x0 - sx) * dy - (s.y0 - sy) * dx) / den;
            if (t > 0 && u >= 0 && u <= 1) best = std::min(best, t);
        }
        double mm = best * 1000;
        std::uniform_real_distribution<double> u01(0, 1);
        if (tiltSide != 0 && side == tiltSide) {
            bool moving = std::fabs(wL) + std::fabs(wR) > 0.5;
            if (u01(rng) < (moving ? floorMoving : floorStill)) mm = std::min(mm, floorMm);
        }
        if (tiltSide != 0 && side == -tiltSide && u01(rng) < dropProb) return TOF_INVALID;
        if (measuredTof && mm < 2000)
            mm = cfg::interpTable(mm, cfg::TOF_REAL, side > 0 ? cfg::TOF_L_RAW : cfg::TOF_R_RAW, cfg::TOF_CAL_N);
        mm += std::normal_distribution<double>(0, noiseMm)(rng);
        if (mm > 1200 || mm < 30) return TOF_INVALID;
        return (uint16_t)mm;
    }
};

// ------------------------------------------------------------------ scenarios
struct Scenario {
    std::string name;
    std::vector<Seg> segs;
    double th0 = 0;
    std::vector<double> presses;       // seconds
    double tEnd = 120;
    bool expectDone = true;
    bool measuredTof = true;    // false = ToF perfectos (no casan con las tablas de config.hpp)
    std::vector<double> rewindPresses = {};   // segundos desde la primera entrada en REWIND (no dependen de CRUISE)
    int tiltSide = 0;                                                   // fallos de los ToF (ver Plant)
    double floorMm = 0, floorStill = 0, floorMoving = 0, dropProb = 0;
};

static const char* MS[] = {"INIT", "IDLE", "APPROACH", "AVOID", "ALIGN", "PARK", "ARM", "FIRE", "FLIGHT",
                           "LAND_CHECK", "REWIND", "DONE", "ERROR", "SCAN", "SIDESTEP"};

static MissionState run(const Scenario& sc, bool verbose)
{
    for (auto* u : g_pcnt) delete u;
    g_pcnt.clear();
    std::fill(std::begin(g_gpioLevel), std::end(g_gpioLevel), 0);
    g_gpioLevel[0] = 1;   // BOOT pulled up
    g_simT = 0;
    g_quietLog = !verbose;
    std::printf("\n=== %s ===\n", sc.name.c_str());

    auto* r = new Robot();
    // Robot::begin() minus I2C
    Motor::initTimer(); Servo::initTimer();
    r->mL.begin(); r->mR.begin(); r->winch.begin();
    r->encL.begin(); r->encR.begin();
    r->servo.begin(); r->latch.begin(); r->startBtn.begin(); r->led.begin(); r->jump.begin();
    r->state.modify([&](RobotData& d) { d.imuOk = d.tofLOk = d.tofROk = true; });

    Plant p;
    p.segs = sc.segs;
    p.th = sc.th0;
    p.measuredTof = sc.measuredTof;
    p.tiltSide = sc.tiltSide; p.floorMm = sc.floorMm; p.floorStill = sc.floorStill; p.floorMoving = sc.floorMoving;
    p.dropProb = sc.dropProb;

    uint64_t lastImuUs = 0;
    uint32_t n = 0;
    bool prevBtn = false;
    const float dt = 0.01f;
    MissionState prev = MissionState::INIT;
    std::string trace = "INIT";
    double flightStart = -1, nextTof = 0.07;
    int maxWinchMs = 0, winchMs = 0;
    double rewindT = -1;

    for (int ms = 0; ms < (int)(sc.tEnd * 1000); ms++) {
        g_simT = ms / 1000.0;
        // button
        g_gpioLevel[0] = 1;
        for (double t : sc.presses) if (g_simT >= t && g_simT < t + 0.1) g_gpioLevel[0] = 0;
        if (rewindT < 0 && r->mission.state() == MissionState::REWIND) rewindT = g_simT;
        if (rewindT >= 0)
            for (double t : sc.rewindPresses)
                if (g_simT >= rewindT + t && g_simT < rewindT + t + 0.1) g_gpioLevel[0] = 0;
        // plant
        MissionState ms_ = r->mission.state();
        bool flying = flightStart >= 0 && g_simT - flightStart < 0.45;
        p.step(0.001, r->mL.duty(), r->mR.duty(), flying);
        if (r->winch.duty() > 0.01f) winchMs++; else { maxWinchMs = std::max(maxWinchMs, winchMs); winchMs = 0; }

        // sensor tasks
        if (ms % 10 == 0) {
            ImuSample s;
            s.gz = p.yawRate * 57.29578 + std::normal_distribution<double>(0, 0.2)(p.rng);
            if (r->jump.state() == JumpState::FIRING && flightStart < 0) flightStart = g_simT;
            if (flying) { s.az = 0.05f; }
            else if (flightStart >= 0 && g_simT - flightStart < 0.47) { s.az = 3.2f; }   // impact
            else if (flightStart >= 0) { s.az = std::cos(0.09f); s.ax = std::sin(0.09f); }  // ~5 deg on the step
            uint64_t us = esp_timer_get_time();
            r->state.modify([&](RobotData& d) { d.imu = s; d.imuStampUs = us; });
        }
        if (g_simT >= nextTof) {
            uint16_t l = p.tof(+1), rr = p.tof(-1);
            r->state.modify([&](RobotData& d) { d.tofL = l; d.tofR = rr; d.tofSeq++; });
            nextTof += cfg::TOF_LONG_RANGE ? 0.13 : 0.071;   // dos lecturas seguidas + 5 ms
        }

        if (ms % 10 != 0) continue;
        // ---- controlTask body (src/tasks.cpp) ----
        RobotData d = r->state.get();
        if (d.imuStampUs != lastImuUs) {
            float idt = lastImuUs ? std::clamp((d.imuStampUs - lastImuUs) * 1e-6f, 0.001f, 0.05f) : dt;
            lastImuUs = d.imuStampUs;
            r->att.update(d.imu, idt);
        }
        r->startBtn.update(static_cast<uint32_t>(esp_timer_get_time() / 1000));
        bool btn = r->startBtn.pressed();
        if (btn && !prevBtn && r->autoMission) r->mission.buttonPressed();
        prevBtn = btn;
        r->drive.update(dt);
        r->jump.update(dt);
        r->odom.update(r->drive.crankL(), r->drive.crankR(), r->att.yaw(), dt);
        if (++n % 5 == 0 && r->autoMission) r->mission.update(0.05f);
        r->state.modify([&](RobotData& s) {
            s.crankL = r->drive.crankL(); s.crankR = r->drive.crankR();
            s.jump = r->jump.state();
            s.odom = r->odom.pose(); s.speed = r->odom.speed();
        });
        // ------------------------------------------
        MissionState now = r->mission.state();
        if (getenv("DBG") && ms % 500 == 0 && now != MissionState::IDLE && now != MissionState::DONE)
            std::printf("  t=%.1f %s tof=%u/%u duty=%.2f/%.2f wtrue=%.2f/%.2f enc=%.2f/%.2f x=%.3f yaw=%.1f\n", g_simT, MS[(int)now], d.tofL, d.tofR,
                        r->mL.duty(), r->mR.duty(), p.wL, p.wR, r->drive.crankL(), r->drive.crankR(), p.x, p.th*57.3);
        if (now != prev) {
            char b[160];
            if (now == MissionState::SCAN) std::snprintf(b, sizeof b, " -> SCAN@%.1fs[true yaw %.1f deg, x %.3f]", g_simT, p.th * 57.3, p.x);
            else std::snprintf(b, sizeof b, " -> %s@%.1fs", MS[(int)now], g_simT);
            trace += b;
            prev = now;
        }
        (void)ms_;
    }
    std::printf("%s\n", trace.c_str());
    std::printf("final: %s  jump=%d  pose=(%.3f, %.3f, %.1f deg)  odom=(%.3f, %.3f)  crank true L/R=%.2f/%.2f enc=%.2f/%.2f  longest winch run=%d ms\n",
                MS[(int)r->mission.state()], (int)r->jump.state(), p.x, p.y, p.th * 57.3,
                r->odom.pose().x, r->odom.pose().y, std::fmod(p.qL, 2 * M_PI), std::fmod(p.qR, 2 * M_PI),
                r->drive.crankL(), r->drive.crankR(), maxWinchMs);
    MissionState f = r->mission.state();
    delete r;
    return f;
}

int main(int argc, char** argv)
{
    bool verbose = false;
    std::string only;
    if (const char* d = getenv("SIM_DEADBAND")) Plant::DEAD = atof(d);
    std::printf("zona muerta de los motores: duty < %.2f no mueve (SIM_DEADBAND)\n", Plant::DEAD);
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "-v") verbose = true; else only = a;
    }
    Seg wall{1.0, -1.5, 1.0, 1.5};
    std::vector<Scenario> sc = {
        {"wall ahead, square", {wall}, 0.0, {1.0}, 120, true},
        {"power on, no button (AUTO_START)", {wall}, 0.0, {}, 120, true},
        {"wall ahead, robot 12 deg off", {wall}, 0.21, {1.0}, 120, true},
        {"narrow box (10 cm) at 0.6 m, wall at 1.5 m", {{0.6, -0.05, 0.6, 0.05}, {1.5, -2, 1.5, 2}}, 0.0, {1.0}, 150, true},
        {"stop with button during APPROACH, then restart", {wall}, 0.0, {1.0, 3.0, 5.0, 8.0}, 150, true},
        {"stop during REWIND (winch running), then restart", {wall}, 0.0, {1.0}, 150, true, true, {0.5, 6.5, 13.5}},
        {"second run after DONE", {wall}, 0.0, {1.0, 60.0, 61.0}, 150, true},
        {"box 20 cm at 0.6 m, wall at 1.5 m", {{0.6, -0.10, 0.6, 0.10}, {1.5, -2, 1.5, 2}}, 0.0, {1.0}, 150, true},
        {"box 30 cm at 0.6 m, wall at 1.5 m", {{0.6, -0.15, 0.6, 0.15}, {1.5, -2, 1.5, 2}}, 0.0, {1.0}, 150, true},
        {"box 30 cm offset left, wall at 1.5 m", {{0.6, -0.05, 0.6, 0.25}, {1.5, -2, 1.5, 2}}, 0.0, {1.0}, 150, true},
        {"wall ahead, robot -12 deg off", {wall}, -0.21, {1.0}, 120, true},
        {"nothing ahead", {}, 0.0, {1.0}, 100, false},
        // ToF derecho inclinado: ve el suelo a 22 cm en el 60 % de las lecturas andando y el 10 % parado;
        // el izquierdo (el fiable) da un 15 % de lecturas vacias
        {"tilted right ToF + left dropouts", {wall}, 0.0, {1.0}, 120, true, true, {}, -1, 220, 0.10, 0.60, 0.15},
        {"tilted right ToF + left dropouts, 12 deg off", {wall}, 0.21, {1.0}, 120, true, true, {}, -1, 220, 0.10, 0.60, 0.15},
        {"tilted right ToF + left dropouts, -12 deg off", {wall}, -0.21, {1.0}, 120, true, true, {}, -1, 220, 0.10, 0.60, 0.15},
    };
    int fails = 0;
    for (auto& s : sc) {
        if (!only.empty() && only != "all" && s.name.find(only) == std::string::npos) continue;
        bool done = run(s, verbose) == MissionState::DONE;
        if (done != s.expectDone) { fails++; std::printf("  ** FALLO: se esperaba %s\n", s.expectDone ? "DONE" : "no DONE"); }
    }
    std::printf("\n%d escenario(s) con resultado inesperado\n", fails);
    return fails ? 1 : 0;
}
