#pragma once
#include <cstdint>
#include "driver/gpio.h"
#include "scaler/I2cBus.hpp"
#include "scaler/Types.hpp"
extern "C" {
#include "vl53l0x.h"
}

namespace scaler {

// VL53L0X con XSHUT propio para cambiarle la direccion I2C (ambos arrancan en 0x29).
// Secuencia (Robot::begin): powerDown() de los dos, luego begin() de uno en uno.
class TofSensor {
public:
    TofSensor(I2cBus& bus, gpio_num_t xshut, uint8_t newAddr);
    void powerDown();
    bool begin();
    uint16_t readMm();                 // TOF_INVALID si no hay medida valida (bloquea ~budget)
    bool ok() const { return ok_; }

private:
    I2cBus& bus_;
    gpio_num_t xshut_;
    uint8_t addr_;
    vl53l0x_t dev_{};
    bool ok_ = false;
};

}  // namespace scaler
