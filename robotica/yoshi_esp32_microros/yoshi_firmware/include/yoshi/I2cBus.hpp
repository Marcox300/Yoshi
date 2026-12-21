#pragma once
#include <atomic>
#include <cstdint>
#include "driver/gpio.h"
#include "driver/i2c_master.h"

namespace yoshi {

// Un unico bus I2C compartido por los 2 ToF y el MPU6050. El driver i2c_master serializa las transacciones de
// varias tareas; si el controlador se queda colgado (ruido de motores), recoverIfNeeded() resetea el bus.
class I2cBus {
public:
    esp_err_t begin(gpio_num_t sda, gpio_num_t scl);
    i2c_master_bus_handle_t handle() const { return bus_; }
    esp_err_t addDevice(uint8_t addr, uint32_t hz, i2c_master_dev_handle_t* out);
    bool probe(uint8_t addr);
    void noteError(esp_err_t e)               // lo llaman los drivers tras cada transaccion
    {
        if (e == ESP_ERR_INVALID_STATE || e == ESP_ERR_TIMEOUT) fault_ = true;
    }
    bool recoverIfNeeded(uint32_t nowMs);      // una sola tarea (imu); como mucho un reset cada 500 ms
    uint32_t resets() const { return resets_; }

private:
    i2c_master_bus_handle_t bus_ = nullptr;
    std::atomic<bool> fault_{false};
    std::atomic<uint32_t> resets_{0};
    uint32_t lastResetMs_ = 0;
};

}  // namespace yoshi
