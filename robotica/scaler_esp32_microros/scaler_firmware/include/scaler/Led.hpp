#pragma once
#include <cstdint>
#include "driver/gpio.h"

namespace scaler {

class Led {
public:
    enum class Mode { OFF, ON, SLOW, FAST };
    explicit Led(gpio_num_t pin) : pin_(pin) {}
    void begin();
    void setMode(Mode m) { mode_ = m; }
    void update(uint32_t nowMs);

private:
    gpio_num_t pin_;
    Mode mode_ = Mode::OFF;
};

}  // namespace scaler
