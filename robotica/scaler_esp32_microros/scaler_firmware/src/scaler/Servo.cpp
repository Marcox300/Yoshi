#include "scaler/Servo.hpp"
#include <algorithm>
#include "scaler/config.hpp"

namespace scaler {

static constexpr uint32_t PERIOD_US = 20000;
static constexpr uint32_t MAX_DUTY = (1U << static_cast<int>(cfg::SERVO_PWM_BITS)) - 1U;

Servo::Servo(gpio_num_t pin, ledc_channel_t ch) : pin_(pin), ch_(ch) {}

void Servo::initTimer()
{
    ledc_timer_config_t t = {};
    t.speed_mode = LEDC_LOW_SPEED_MODE;
    t.duty_resolution = cfg::SERVO_PWM_BITS;
    t.timer_num = cfg::SERVO_TIMER;
    t.freq_hz = 50;
    t.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));
}

void Servo::begin()
{
    ledc_channel_config_t c = {};
    c.gpio_num = pin_;
    c.speed_mode = LEDC_LOW_SPEED_MODE;
    c.channel = ch_;
    c.intr_type = LEDC_INTR_DISABLE;
    c.timer_sel = cfg::SERVO_TIMER;
    c.duty = 0;
    c.hpoint = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}

void Servo::setAngle(float deg)
{
    deg_ = std::clamp(deg, 0.0f, 180.0f);
    uint32_t pulse = cfg::SERVO_MIN_US + static_cast<uint32_t>(deg_ / 180.0f * (cfg::SERVO_MAX_US - cfg::SERVO_MIN_US));
    uint32_t duty = pulse * MAX_DUTY / PERIOD_US;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch_, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch_);
}

}  // namespace scaler
