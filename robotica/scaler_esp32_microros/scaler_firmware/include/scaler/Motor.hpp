#pragma once
#include "driver/gpio.h"
#include "driver/ledc.h"

namespace scaler {

// Un canal de TB6612FNG (PWM + IN1 + IN2). duty en -1..1 (+ = sentido "positivo").
class Motor {
public:
    Motor(gpio_num_t pwm, gpio_num_t in1, gpio_num_t in2, ledc_channel_t ch, bool invert = false);
    static void initTimer();          // una vez: timer LEDC de los motores (20 kHz)
    void begin();
    void setDuty(float duty);
    void coast();                     // parada libre
    void brake();                     // freno (cortocircuito)
    float duty() const { return duty_; }

private:
    void write(int in1, int in2, uint32_t pwm);
    gpio_num_t pwm_, in1_, in2_;
    ledc_channel_t ch_;
    bool invert_;
    float duty_ = 0.0f;
};

}  // namespace scaler
