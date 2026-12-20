#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#define VL53L0X_DEFAULT_ADDR 0x29

typedef enum {
    VL53L0X_VCSEL_PERIOD_PRE_RANGE = 0,
    VL53L0X_VCSEL_PERIOD_FINAL_RANGE = 1,
} vl53l0x_vcsel_period_t;

typedef struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
    uint8_t address;
    uint32_t i2c_clk_hz;
    uint8_t stop_variable;
    uint32_t measurement_timing_budget_us;
    uint32_t timeout_ms;
    bool initialized;
} vl53l0x_t;

typedef struct {
    uint16_t distance_mm;
    uint8_t range_status; // 11 = valid measurement (ST device status)
    float signal_mcps;
    float ambient_mcps;
    bool valid;
} vl53l0x_measurement_t;

esp_err_t vl53l0x_init(vl53l0x_t *sensor,
                       i2c_master_bus_handle_t bus,
                       uint8_t address,
                       uint32_t i2c_clk_hz);

esp_err_t vl53l0x_set_address(vl53l0x_t *sensor, uint8_t new_addr);

esp_err_t vl53l0x_set_signal_rate_limit(vl53l0x_t *sensor, float limit_mcps);

esp_err_t vl53l0x_set_timing_budget_us(vl53l0x_t *sensor, uint32_t budget_us);

esp_err_t vl53l0x_set_vcsel_pulse_period(vl53l0x_t *sensor,
                                         vl53l0x_vcsel_period_t type,
                                         uint8_t period_pclks);

/**
 * Enable long-range profile: 0.1 MCPS limit, VCSEL 18/14 pclks, 60 ms budget.
 */
esp_err_t vl53l0x_configure_long_range(vl53l0x_t *sensor);

esp_err_t vl53l0x_read_single(vl53l0x_t *sensor, vl53l0x_measurement_t *out);

void vl53l0x_deinit(vl53l0x_t *sensor);

#endif // VL53L0X_H
