#include "yoshi/JumpMechanism.hpp"
#include <algorithm>
#include "esp_log.h"
#include "esp_timer.h"
#include "yoshi/config.hpp"

namespace yoshi {

static const char* TAG = "jump";
static uint32_t nowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

JumpMechanism::JumpMechanism(Motor& w, Servo& s, LimitSwitch& sw)
    : winch_(w), servo_(s), sw_(sw) {}

void JumpMechanism::begin()
{
    servo_.setAngle(cfg::SERVO_REST_DEG);
    winch_.coast();
    t0_ = nowMs();
}

uint32_t JumpMechanism::msIn() const { return nowMs() - t0_; }

void JumpMechanism::go(JumpState s)
{
    ESP_LOGI(TAG, "%d -> %d (%lu ms)", (int)st_, (int)s, (unsigned long)msIn());
    st_ = s;
    t0_ = nowMs();
    switch (s) {
        case JumpState::LOADING:  servo_.setAngle(cfg::SERVO_REST_DEG); break;
        case JumpState::FIRING:   winch_.coast(); servo_.setAngle(cfg::SERVO_FIRE_DEG); break;
        case JumpState::FAULT:    winch_.coast(); servo_.setAngle(cfg::SERVO_REST_DEG); break;
        default: break;
    }
}

void JumpMechanism::requestLoad()
{
    if (st_ == JumpState::UNKNOWN || st_ == JumpState::AIRBORNE || st_ == JumpState::FAULT) {
        retries_ = 0;
        go(JumpState::LOADING);
    }
}

void JumpMechanism::requestFire()
{
    if (st_ == JumpState::READY) go(JumpState::FIRING);
}

void JumpMechanism::notifyLanded()
{
    if (st_ == JumpState::AIRBORNE) go(JumpState::UNKNOWN);
}

void JumpMechanism::abort()
{
    // READY: nada se mueve y el carro sigue enganchado; pasar a FAULT obligaria a recargar a ciegas
    // (sin final de carrera el winch tensaria WINCH_LOAD_FIXED_MS contra un mecanismo ya cargado).
    if (st_ == JumpState::READY) {
        winch_.coast();
        servo_.setAngle(cfg::SERVO_REST_DEG);
        return;
    }
    go(JumpState::FAULT);
}

void JumpMechanism::update(float)
{
    sw_.update(nowMs());
    switch (st_) {
        case JumpState::UNKNOWN:
        case JumpState::READY:
        case JumpState::AIRBORNE:
        case JumpState::FAULT:
            winch_.coast();
            break;
        case JumpState::LOADING:
            winch_.setDuty(cfg::WINCH_LOAD_DUTY);
            if (cfg::WINCH_USE_SWITCH ? sw_.pressed() : msIn() >= cfg::WINCH_LOAD_FIXED_MS) {
                go(JumpState::SLACKING);
            } else if (cfg::WINCH_USE_SWITCH && msIn() > cfg::WINCH_LOAD_TIMEOUT_MS) {
                ESP_LOGE(TAG, "timeout tensando: el switch no ha clicado");
                go(JumpState::FAULT);
            }
            break;
        case JumpState::SLACKING:
            if (msIn() < cfg::WINCH_SLACK_MS) {
                winch_.setDuty(-cfg::WINCH_SLACK_DUTY);   // afloja: sin tension inversa en el motor
            } else {
                winch_.coast();
                if (msIn() >= cfg::WINCH_SLACK_MS + cfg::WINCH_SETTLE_MS) {
                    if (!cfg::WINCH_USE_SWITCH || !sw_.pressed()) {
                        go(JumpState::READY);             // carro asentado en el gancho
                    } else if (++retries_ <= cfg::WINCH_RETRIES) {
                        go(JumpState::LOADING);
                    } else {
                        ESP_LOGE(TAG, "el carro no asienta (switch sigue pulsado)");
                        go(JumpState::FAULT);
                    }
                }
            }
            break;
        case JumpState::FIRING:
            winch_.coast();
            if (msIn() >= cfg::FIRE_HOLD_MS) {
                servo_.setAngle(cfg::SERVO_REST_DEG);     // vuelve para que el gancho pueda reengancharse
                go(JumpState::AIRBORNE);
            }
            break;
    }
}

float JumpMechanism::carriageStrokeM() const
{
    switch (st_) {
        case JumpState::FIRING:
        case JumpState::AIRBORNE:
        case JumpState::FAULT:
        case JumpState::UNKNOWN:
            return st_ == JumpState::UNKNOWN ? 0.0f : cfg::CARRIAGE_STROKE_M;
        case JumpState::LOADING: {
            float f = std::min(1.0f, static_cast<float>(msIn()) / cfg::WINCH_LOAD_NOMINAL_MS);
            return cfg::CARRIAGE_STROKE_M * (1.0f - f);
        }
        default: return 0.0f;
    }
}

}  // namespace yoshi
