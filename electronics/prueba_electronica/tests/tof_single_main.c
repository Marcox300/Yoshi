#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "vl53l0x.h"

#ifndef TOF_TEST_XSHUT_GPIO
#define TOF_TEST_XSHUT_GPIO 16
#endif
#ifndef TOF_TEST_OTHER_XSHUT_GPIO
#define TOF_TEST_OTHER_XSHUT_GPIO 17
#endif
#ifndef TOF_TEST_NAME
#define TOF_TEST_NAME "ToF"
#endif

static const char *TAG = "tof_individual";
#define PIN_I2C_SDA GPIO_NUM_32
#define PIN_I2C_SCL GPIO_NUM_22
#define PIN_TOF_XSHUT ((gpio_num_t)TOF_TEST_XSHUT_GPIO)
#define PIN_OTHER_XSHUT ((gpio_num_t)TOF_TEST_OTHER_XSHUT_GPIO)
#define I2C_CLK_HZ 100000

static i2c_master_bus_handle_t s_i2c_bus;
static vl53l0x_t s_tof;

static bool init_tof(void)
{
    gpio_config_t xshut_cfg = {
        .pin_bit_mask = (1ULL << PIN_TOF_XSHUT) | (1ULL << PIN_OTHER_XSHUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&xshut_cfg));

    // Mantiene apagado el otro ToF para que no compita en la dirección 0x29.
    gpio_set_level(PIN_OTHER_XSHUT, 0);
    gpio_set_level(PIN_TOF_XSHUT, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(PIN_TOF_XSHUT, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    esp_err_t err = vl53l0x_init(&s_tof, s_i2c_bus, VL53L0X_DEFAULT_ADDR, I2C_CLK_HZ);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s no responde en 0x29: %s", TOF_TEST_NAME, esp_err_to_name(err));
        return false;
    }
    err = vl53l0x_configure_long_range(&s_tof);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s detectado, pero fallo la configuración: %s",
                 TOF_TEST_NAME, esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "%s detectado correctamente en 0x29; SDA=GPIO32, SCL=GPIO22",
             TOF_TEST_NAME);
    return true;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Prueba individual de %s", TOF_TEST_NAME);
    ESP_LOGI(TAG, "SDA=GPIO32, SCL=GPIO22, XSHUT=GPIO%d", PIN_TOF_XSHUT);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_i2c_bus));

    while (!init_tof()) {
        ESP_LOGW(TAG, "Revisa VCC=3V3, GND, SDA=32, SCL=22 y XSHUT=GPIO%d; reintento en 2 s",
                 PIN_TOF_XSHUT);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    while (1) {
        vl53l0x_measurement_t m;
        esp_err_t err = vl53l0x_read_single(&s_tof, &m);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "%s: error de lectura: %s", TOF_TEST_NAME, esp_err_to_name(err));
        } else if (m.valid && m.distance_mm < 8190) {
            ESP_LOGI(TAG, "%s: %u mm (%.1f cm)", TOF_TEST_NAME,
                     m.distance_mm, m.distance_mm / 10.0f);
        } else {
            ESP_LOGW(TAG, "%s: fuera de rango/medida no válida (status=%u)",
                     TOF_TEST_NAME, m.range_status);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
