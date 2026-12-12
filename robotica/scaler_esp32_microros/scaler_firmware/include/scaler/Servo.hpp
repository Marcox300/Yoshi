#pragma once
#include "driver/gpio.h"
#include "driver/ledc.h"

namespace scaler {

class Servo {   // SG90, 50 Hz, 500-2400 us
public:
    Servo(gpio_num_t pin, ledc_channel_t ch);
    static void initTimer();
    void begin();
    void setAngle(float deg);
    float angle() const { return deg_; }

private:
    gpio_num_t pin_;
    ledc_channel_t ch_;
    float deg_ = 0.0f;
};

}  // namespace scaler
