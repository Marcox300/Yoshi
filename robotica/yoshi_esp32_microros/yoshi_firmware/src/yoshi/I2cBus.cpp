#include "yoshi/I2cBus.hpp"
#include "esp_log.h"

namespace yoshi {

static const char* TAG = "i2c";

esp_err_t I2cBus::begin(gpio_num_t sda, gpio_num_t scl)
{
    i2c_master_bus_config_t c = {};
    c.i2c_port = I2C_NUM_0;
    c.sda_io_num = sda;
    c.scl_io_num = scl;
    c.clk_source = I2C_CLK_SRC_DEFAULT;
    c.glitch_ignore_cnt = 7;
    c.flags.enable_internal_pullup = true;
    return i2c_new_master_bus(&c, &bus_);
}

esp_err_t I2cBus::addDevice(uint8_t addr, uint32_t hz, i2c_master_dev_handle_t* out)
{
    i2c_device_config_t d = {};
    d.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    d.device_address = addr;
    d.scl_speed_hz = hz;
    return i2c_master_bus_add_device(bus_, &d, out);
}

bool I2cBus::probe(uint8_t addr)
{
    return i2c_master_probe(bus_, addr, 50) == ESP_OK;
}

bool I2cBus::recoverIfNeeded(uint32_t nowMs)
{
    if (!fault_ || nowMs - lastResetMs_ < 500) return false;
    fault_ = false;
    lastResetMs_ = nowMs;
    esp_err_t e = i2c_master_bus_reset(bus_);
    resets_++;
    ESP_LOGW(TAG, "bus I2C reiniciado (%s), total %lu", esp_err_to_name(e), (unsigned long)resets_.load());
    return e == ESP_OK;
}

}  // namespace yoshi
