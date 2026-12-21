#include "yoshi/TofSensor.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "yoshi/config.hpp"

namespace yoshi {

static const char* TAG = "tof";

TofSensor::TofSensor(I2cBus& bus, gpio_num_t xshut, uint8_t newAddr) : bus_(bus), xshut_(xshut), addr_(newAddr) {}

void TofSensor::powerDown()
{
    gpio_config_t g = {};
    g.pin_bit_mask = 1ULL << xshut_;
    g.mode = GPIO_MODE_OUTPUT;
    gpio_config(&g);
    gpio_set_level(xshut_, 0);
    vTaskDelay(pdMS_TO_TICKS(15));
}

bool TofSensor::begin()
{
    gpio_set_level(xshut_, 1);
    vTaskDelay(pdMS_TO_TICKS(15));
    esp_err_t err = vl53l0x_init(&dev_, bus_.handle(), VL53L0X_DEFAULT_ADDR, cfg::I2C_HZ);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "VL53L0X (XSHUT %d) no responde: %s", (int)xshut_, esp_err_to_name(err));
        return ok_ = false;
    }
    err = cfg::TOF_LONG_RANGE ? vl53l0x_configure_long_range(&dev_)
                              : vl53l0x_set_timing_budget_us(&dev_, cfg::TOF_BUDGET_US);
    if (err != ESP_OK) ESP_LOGW(TAG, "VL53L0X (XSHUT %d): no se pudo configurar el modo", (int)xshut_);
    err = vl53l0x_set_address(&dev_, addr_);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "no se pudo mover a 0x%02X: %s", addr_, esp_err_to_name(err));
        return ok_ = false;
    }
    ESP_LOGI(TAG, "VL53L0X listo en 0x%02X", addr_);
    return ok_ = true;
}

uint16_t TofSensor::readMm()
{
    if (!ok_) return TOF_INVALID;
    vl53l0x_measurement_t m;
    esp_err_t err = vl53l0x_read_single(&dev_, &m);
    bus_.noteError(err);
    if (err != ESP_OK || !m.valid) return TOF_INVALID;
    return m.distance_mm;
}

}  // namespace yoshi
