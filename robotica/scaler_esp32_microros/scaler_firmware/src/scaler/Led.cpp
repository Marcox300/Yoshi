#include "scaler/Led.hpp"

namespace scaler {

void Led::begin()
{
    gpio_config_t g = {};
    g.pin_bit_mask = 1ULL << pin_;
    g.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&g));
    gpio_set_level(pin_, 0);
}

void Led::update(uint32_t nowMs)
{
    int level = 0;
    switch (mode_) {
        case Mode::OFF:  level = 0; break;
        case Mode::ON:   level = 1; break;
        case Mode::SLOW: level = (nowMs / 500) & 1; break;
        case Mode::FAST: level = (nowMs / 100) & 1; break;
    }
    gpio_set_level(pin_, level);
}

}  // namespace scaler
