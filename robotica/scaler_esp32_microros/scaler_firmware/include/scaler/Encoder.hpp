#pragma once
#include <cstdint>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

namespace scaler {

// Encoder con PCNT. Con pinB se decodifica cuadratura x4. Con pinB = GPIO_NUM_NC
// se cuentan flancos ascendentes y setDirection() aplica el sentido ordenado al motor.
// update() se llama desde DriveTrain a 100 Hz; slot() presenta ticks firmados en modulo una vuelta.
class Encoder {
public:
    Encoder(gpio_num_t a, gpio_num_t b, float ticksPerRev, bool invert = false);
    void begin();
    void update();
    void setDirection(int dir) { dir_ = dir > 0 ? 1 : dir < 0 ? -1 : 0; } // solo un canal; 0 ignora pulsos parado
    void reset();
    int32_t ticks() const { return ticks_; }
    int32_t slot() const; // posicion modular [0, ticksPerRev_-1]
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
