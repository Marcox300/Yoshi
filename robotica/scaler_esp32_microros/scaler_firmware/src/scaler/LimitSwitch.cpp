#include "scaler/LimitSwitch.hpp"

namespace scaler {

LimitSwitch::LimitSwitch(gpio_num_t pin, bool activeLow, bool internalPullup, uint32_t debounceMs)
    : pin_(pin), activeLow_(activeLow), pullup_(internalPullup), debounceMs_(debounceMs) {}

void LimitSwitch::begin()
{
    if (pin_ == GPIO_NUM_NC) {
        stable_ = candidate_ = false;
        return;
    }
    gpio_config_t g = {};
    g.pin_bit_mask = 1ULL << pin_;
    g.mode = GPIO_MODE_INPUT;
    g.pull_up_en = pullup_ ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    g.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&g));
    bool raw = (gpio_get_level(pin_) == 0) == activeLow_;
    stable_ = candidate_ = raw;
}

void LimitSwitch::update(uint32_t nowMs)
{
    if (pin_ == GPIO_NUM_NC) return;
    bool raw = (gpio_get_level(pin_) == 0) == activeLow_;
    if (raw != candidate_) {
        candidate_ = raw;
        since_ = nowMs;
    } else if (candidate_ != stable_ && nowMs - since_ >= debounceMs_) {
        stable_ = candidate_;
    }
}

}  // namespace scaler
