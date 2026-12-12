#include "scaler/I2cBus.hpp"

namespace scaler {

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

}  // namespace scaler
