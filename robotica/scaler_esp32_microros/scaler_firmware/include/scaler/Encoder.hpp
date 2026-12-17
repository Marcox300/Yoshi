#pragma once
#include <cstdint>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

namespace scaler {

// Encoder con PCNT. Con pinB se decodifica cuadratura x4 (invert cambia el signo). Con pinB = GPIO_NUM_NC
// (un canal) solo se cuentan pulsos y el sentido lo da setDirection() (el que se ordena al motor).
// update() hay que llamarlo periodicamente (lo hacen DriveTrain y JumpMechanism a 100 Hz).
class Encoder {
public:
    Encoder(gpio_num_t a, gpio_num_t b, float ticksPerRev, bool invert = false);
    void begin();
    void update();
    void setDirection(int dir) { dir_ = dir >= 0 ? 1 : -1; }   // solo un canal
    void reset();
    int32_t ticks() const { return ticks_; }
    float rad() const { return static_cast<float>(ticks_) * 6.2831853f / ticksPerRev_; }

private:
    gpio_num_t a_, b_;
    float ticksPerRev_;
    bool quad_, invert_;
    pcnt_unit_handle_t unit_ = nullptr;
    int last_ = 0;
    int dir_ = 1;
    int32_t ticks_ = 0;
};

}  // namespace scaler
