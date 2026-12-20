#pragma once
#include <cstdint>
#include "scaler/Encoder.hpp"
#include "scaler/LimitSwitch.hpp"
#include "scaler/Motor.hpp"
#include "scaler/Servo.hpp"
#include "scaler/Types.hpp"

namespace scaler {

// Winch JGA25: se tensa hasta que el microswitch dispara (con timeout, nunca se calan),
// se afloja un tiempo fijo para que el carro caiga sobre el gancho, y el SG90 lo suelta.
// El encoder del winch no interviene en el control: los ticks de cada fase salen en el log para calibrar.
//   UNKNOWN -> LOADING -> SLACKING -> READY -> FIRING -> AIRBORNE -> (requestLoad) LOADING ...
// El switch clica al pasar el carro del gancho y se suelta al asentarse: READY exige switch suelto.
class JumpMechanism {
public:
    JumpMechanism(Motor& winch, Encoder& enc, Servo& latch, LimitSwitch& sw);
    void begin();
    void requestLoad();
    void requestFire();            // solo desde READY
    void notifyLanded();           // AIRBORNE -> UNKNOWN
    void abort();                  // winch parado, servo en reposo, FAULT
    void update(float dt);         // 100 Hz
    JumpState state() const { return st_; }
    bool switchPressed() const { return sw_.pressed(); }
    float servoDeg() const { return servo_.angle(); }
    float carriageStrokeM() const;  // ESTIMADA por estado/tiempo (no hay sensor)

private:
    void go(JumpState s);
    uint32_t msIn() const;
    Motor& winch_;
    Encoder& enc_;
    Servo& servo_;
    LimitSwitch& sw_;
    JumpState st_ = JumpState::READY;  // el mecanismo arranca cargado
    uint32_t t0_ = 0;
    int32_t ticks0_ = 0;           // encoder del winch al entrar en el estado
    int retries_ = 0;
};

}  // namespace scaler
