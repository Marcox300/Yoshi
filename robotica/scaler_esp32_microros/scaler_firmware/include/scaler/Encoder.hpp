#pragma once
#include <cstdint>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

namespace scaler {

// Encoder con PCNT. Con pinB = GPIO_NUM_NC (encoder optico de un canal) solo se cuentan pulsos y el
// sentido lo da setDirection() (el que se ordena al motor). Con pinB se decodifica cuadratura x4.
// update() hay que llamarlo periodicamente (lo hace DriveTrain a 100 Hz).
class Encoder {
public:
    Encoder(gpio_num_t a, gpio_num_t b, float ticksPerRev);
    void begin();
    void update();
    void setDirection(int dir) { dir_ = dir >= 0 ? 1 : -1; }   // solo un canal
    void reset();
    int32_t ticks() const { return ticks_; }
    float rad() const { return static_cast<float>(ticks_) * 6.2831853f / ticksPerRev_; }

private:
    gpio_num_t a_, b_;
    float ticksPerRev_;
    bool quad_;
    pcnt_unit_handle_t unit_ = nullptr;
    int last_ = 0;
    int dir_ = 1;
    int32_t ticks_ = 0;
};

}  // namespace scaler
