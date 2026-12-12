#pragma once
#include <cstdint>
#include "driver/gpio.h"

namespace scaler {

class LimitSwitch {   // KW12-3 con antirrebote por software (ademas del condensador)
public:
    LimitSwitch(gpio_num_t pin, bool activeLow, bool internalPullup, uint32_t debounceMs = 20);
    void begin();
    void update(uint32_t nowMs);
    bool pressed() const { return stable_; }

private:
    gpio_num_t pin_;
    bool activeLow_, pullup_;
    uint32_t debounceMs_, since_ = 0;
    bool stable_ = false, candidate_ = false;
};

}  // namespace scaler
