#pragma once
#include "yoshi/Encoder.hpp"
#include "yoshi/Motor.hpp"

namespace yoshi {

// Dos N20 (uno por lado) con una manivela cada uno. Tank steering.
// Modos: Stop (coast), Tank (con bloqueo de fase opcional) y Park (manivelas a PARK_CRANK_RAD).
class DriveTrain {
public:
    DriveTrain(Motor& l, Motor& r, Encoder& el, Encoder& er);
    void setTank(float left, float right);     // -1..1
    void drive(float v, float w);              // v avance, w giro (+ = izquierda)
    void stop();
    void holdPhase(bool on) { lock_ = on; }    // mantiene las manivelas a media vuelta
    void parkLegs();
    bool legsParked() const { return parked_; }
    bool moving() const                        // las patas se mueven (el chasis cabecea)
    {
        return mode_ == Mode::PARK || (mode_ == Mode::TANK && (cmdL_ > 0.02f || cmdL_ < -0.02f ||
                                                               cmdR_ > 0.02f || cmdR_ < -0.02f));
    }
    void update(float dt);                     // 100 Hz
    float crankL() const { return qL_; }
    float crankR() const { return qR_; }

private:
    enum class Mode { STOP, TANK, PARK };
    void apply(Motor& m, Encoder& e, float duty);
    float parkDuty(float q);
    Motor &mL_, &mR_;
    Encoder &eL_, &eR_;
    Mode mode_ = Mode::STOP;
    float cmdL_ = 0, cmdR_ = 0, qL_ = 0, qR_ = 0;
    bool lock_ = true, parked_ = false;
    int parkCnt_ = 0;
};

}  // namespace yoshi
