#include "yoshi/DriveTrain.hpp"
#include <algorithm>
#include <cmath>
#include "yoshi/config.hpp"

namespace yoshi {

static float wrapPi(float a)
{
    while (a > 3.14159265f) a -= 6.2831853f;
    while (a < -3.14159265f) a += 6.2831853f;
    return a;
}

DriveTrain::DriveTrain(Motor& l, Motor& r, Encoder& el, Encoder& er) : mL_(l), mR_(r), eL_(el), eR_(er) {}

void DriveTrain::setTank(float l, float r)
{
    mode_ = Mode::TANK;
    cmdL_ = std::clamp(l, -1.0f, 1.0f);
    cmdR_ = std::clamp(r, -1.0f, 1.0f);
}

void DriveTrain::drive(float v, float w)
{
    float l = v - w, r = v + w;
    float m = std::max(std::fabs(l), std::fabs(r));
    if (m > 1.0f) { l /= m; r /= m; }
    setTank(l, r);
}

void DriveTrain::stop()
{
    mode_ = Mode::STOP;
    cmdL_ = cmdR_ = 0;
}

void DriveTrain::parkLegs()
{
    if (mode_ != Mode::PARK) { parked_ = false; parkCnt_ = 0; }
    mode_ = Mode::PARK;
}

void DriveTrain::apply(Motor& m, Encoder& e, float duty)
{
    if (std::fabs(duty) < 0.02f) duty = 0.0f;                          // parado de verdad
    else if (std::fabs(duty) < cfg::DRIVE_MIN_DUTY) duty = std::copysign(cfg::DRIVE_MIN_DUTY, duty);
    e.setDirection(duty > 0.0f ? 1 : duty < 0.0f ? -1 : 0); // ITR9608 no distingue sentido; usar la orden del controlador
    m.setDuty(duty);
}

// Lejos del objetivo: solo gira hacia delante. Cerca: lazo P (mantiene la posicion).
float DriveTrain::parkDuty(float q)
{
    float e = wrapPi(cfg::PARK_CRANK_RAD - q);
    if (std::fabs(e) < 0.25f) return std::clamp(e / 0.1f, -1.0f, 1.0f) * cfg::PARK_DUTY;
    return cfg::PARK_DUTY;
}

void DriveTrain::update(float)
{
    eL_.update();
    eR_.update();
    qL_ = eL_.rad();
    qR_ = eR_.rad();

    switch (mode_) {
        case Mode::STOP:
            eL_.setDirection(0);
            eR_.setDirection(0);
            mL_.coast();
            mR_.coast();
            break;
        case Mode::TANK: {
            float l = cmdL_, r = cmdR_;
            if (lock_ && l == r && l != 0) {
                // la manivela derecha va media vuelta por delante de la izquierda (como el sim)
                float e = wrapPi(qL_ - qR_ + cfg::PHASE_RAD) * (l > 0 ? 1.0f : -1.0f);
                float k = std::clamp(cfg::PHASE_KP * e, -0.6f, 0.6f);   // e>0: izquierda adelantada
                l *= 1.0f - std::max(k, 0.0f);
                r *= 1.0f + std::min(k, 0.0f);
            }
            apply(mL_, eL_, l);
            apply(mR_, eR_, r);
            break;
        }
        case Mode::PARK: {
            apply(mL_, eL_, parkDuty(qL_));
            apply(mR_, eR_, parkDuty(qR_));
            bool ok = std::fabs(wrapPi(cfg::PARK_CRANK_RAD - qL_)) < cfg::PARK_TOL_RAD &&
                      std::fabs(wrapPi(cfg::PARK_CRANK_RAD - qR_)) < cfg::PARK_TOL_RAD;
            parkCnt_ = ok ? parkCnt_ + 1 : 0;
            parked_ = parkCnt_ >= 20;                                   // 0.2 s estable
            break;
        }
    }
}

}  // namespace yoshi
