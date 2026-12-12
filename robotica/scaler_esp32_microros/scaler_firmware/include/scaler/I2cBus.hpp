#pragma once
#include "driver/gpio.h"
#include "driver/i2c_master.h"

namespace scaler {

// Un unico bus I2C compartido por los 2 ToF y el MPU6050.
class I2cBus {
public:
    esp_err_t begin(gpio_num_t sda, gpio_num_t scl);
    i2c_master_bus_handle_t handle() const { return bus_; }
    esp_err_t addDevice(uint8_t addr, uint32_t hz, i2c_master_dev_handle_t* out);

private:
    i2c_master_bus_handle_t bus_ = nullptr;
};

}  // namespace scaler
