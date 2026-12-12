#include "scaler/Motor.hpp"
#include <algorithm>
#include <cmath>
#include "scaler/config.hpp"

namespace scaler {

static constexpr uint32_t MAX_DUTY = (1U << static_cast<int>(cfg::MOTOR_PWM_BITS)) - 1U;

Motor::Motor(gpio_num_t pwm, gpio_num_t in1, gpio_num_t in2, ledc_channel_t ch, bool invert)
    : pwm_(pwm), in1_(in1), in2_(in2), ch_(ch), invert_(invert) {}

void Motor::initTimer()
{
    ledc_timer_config_t t = {};
    t.speed_mode = LEDC_LOW_SPEED_MODE;
    t.duty_resolution = cfg::MOTOR_PWM_BITS;
    t.timer_num = cfg::MOTOR_TIMER;
    t.freq_hz = cfg::MOTOR_PWM_HZ;
    t.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));
}

void Motor::begin()
{
    gpio_config_t g = {};
    g.pin_bit_mask = (1ULL << in1_) | (1ULL << in2_);
    g.mode = GPIO_MODE_OUTPUT;
    g.pull_up_en = GPIO_PULLUP_DISABLE;
    g.pull_down_en = GPIO_PULLDOWN_DISABLE;
    g.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&g));

    ledc_channel_config_t c = {};
    c.gpio_num = pwm_;
    c.speed_mode = LEDC_LOW_SPEED_MODE;
    c.channel = ch_;
    c.intr_type = LEDC_INTR_DISABLE;
    c.timer_sel = cfg::MOTOR_TIMER;
    c.duty = 0;
    c.hpoint = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&c));
    coast();
}

void Motor::write(int in1, int in2, uint32_t pwm)
{
    gpio_set_level(in1_, in1);
    gpio_set_level(in2_, in2);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch_, pwm);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch_);
}

void Motor::setDuty(float duty)
{
    duty_ = std::clamp(duty, -1.0f, 1.0f);
    float d = invert_ ? -duty_ : duty_;
    if (std::fabs(d) < 0.01f) {
        write(0, 0, 0);
        return;
    }
    write(d > 0 ? 1 : 0, d < 0 ? 1 : 0, static_cast<uint32_t>(std::fabs(d) * MAX_DUTY));
}

void Motor::coast()
{
    duty_ = 0.0f;
    write(0, 0, 0);
}

void Motor::brake()
{
    duty_ = 0.0f;
    write(1, 1, 0);
}

}  // namespace scaler
