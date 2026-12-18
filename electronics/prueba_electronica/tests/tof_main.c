#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "vl53l0x.h"

static const char *TAG = "prueba_tof";

// Pinout coincidente con electronics/README.md
#define PIN_I2C_SDA     GPIO_NUM_32
#define PIN_I2C_SCL     GPIO_NUM_22
#define PIN_TOF1_XSHUT  GPIO_NUM_16  // RX2
#define PIN_TOF2_XSHUT  GPIO_NUM_17  // TX2

#define I2C_CLK_HZ      100000
#define TOF1_NEW_ADDR   0x30
#define TOF2_ADDR       VL53L0X_DEFAULT_ADDR  // 0x29

static i2c_master_bus_handle_t i2c_bus = NULL;
static vl53l0x_t tof1;
static vl53l0x_t tof2;

static void i2c_scan_bus(void)
{
    ESP_LOGI(TAG, "Escaneando bus I2C (SDA=GPIO%d, SCL=GPIO%d)...", PIN_I2C_SDA, PIN_I2C_SCL);
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(i2c_bus, addr, 50) == ESP_OK) {
            ESP_LOGI(TAG, "  -> Dispositivo I2C encontrado en 0x%02X", addr);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGW(TAG, "  -> No se encontro ningun dispositivo I2C (revisa 3V3, GND, SDA=32, SCL=22)");
    }
}

static void init_xshut_pins(void)
{
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << PIN_TOF1_XSHUT) | (1ULL << PIN_TOF2_XSHUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_cfg);

    // Apagar ambos sensores (si tienen XSHUT conectado) para reiniciar direcciones
    gpio_set_level(PIN_TOF1_XSHUT, 0);
    gpio_set_level(PIN_TOF2_XSHUT, 0);
    vTaskDelay(pdMS_TO_TICKS(15));
}

static void init_tof_sensors(void)
{
    init_xshut_pins();

    // 1) Despertar ToF 1 (o detectar 1 solo sensor sin XSHUT conectado)
    gpio_set_level(PIN_TOF1_XSHUT, 1);
    vTaskDelay(pdMS_TO_TICKS(15));

    if (vl53l0x_init(&tof1, i2c_bus, VL53L0X_DEFAULT_ADDR, I2C_CLK_HZ) == ESP_OK) {
        vl53l0x_configure_long_range(&tof1);
        if (vl53l0x_set_address(&tof1, TOF1_NEW_ADDR) == ESP_OK) {
            ESP_LOGI(TAG, "[OK] ToF 1 inicializado (largo alcance) y movido a 0x%02X", TOF1_NEW_ADDR);
        } else {
            ESP_LOGW(TAG, "[WARN] ToF 1 inicializado en 0x%02X pero no se pudo cambiar direccion",
                     VL53L0X_DEFAULT_ADDR);
        }
    } else if (vl53l0x_init(&tof1, i2c_bus, TOF1_NEW_ADDR, I2C_CLK_HZ) == ESP_OK) {
        vl53l0x_configure_long_range(&tof1);
        // Caso: 1 sensor sin XSHUT conectado tras un reset por software de la ESP32
        ESP_LOGI(TAG, "[OK] ToF 1 detectado directamente en 0x%02X (largo alcance)", TOF1_NEW_ADDR);
    } else {
        ESP_LOGW(TAG, "[--] ToF 1 no detectado");
    }

    // 2) Despertar ToF 2 (si hay un segundo sensor con XSHUT en GPIO 17)
    gpio_set_level(PIN_TOF2_XSHUT, 1);
    vTaskDelay(pdMS_TO_TICKS(15));

    if (vl53l0x_init(&tof2, i2c_bus, TOF2_ADDR, I2C_CLK_HZ) == ESP_OK) {
        vl53l0x_configure_long_range(&tof2);
        ESP_LOGI(TAG, "[OK] ToF 2 inicializado en 0x%02X (largo alcance)", TOF2_ADDR);
    } else {
        ESP_LOGI(TAG, "[--] ToF 2 no detectado (normal si solo has conectado 1 sensor)");
    }

    if (!tof1.initialized && !tof2.initialized) {
        i2c_scan_bus();
    }
}

static void format_measurement(const vl53l0x_t *sensor, char *dst, size_t dst_len)
{
    if (!sensor->initialized) {
        snprintf(dst, dst_len, "no conectado");
        return;
    }

    vl53l0x_measurement_t m;
    esp_err_t err = vl53l0x_read_single((vl53l0x_t *)sensor, &m);
    if (err != ESP_OK) {
        snprintf(dst, dst_len, "ERR (%s)", esp_err_to_name(err));
    } else if (m.valid) {
        snprintf(dst, dst_len, "%4u mm (%5.1f cm) [sig=%.2f amb=%.2f]",
                 m.distance_mm, m.distance_mm / 10.0f, m.signal_mcps, m.ambient_mcps);
    } else if (m.distance_mm >= 8190) {
        snprintf(dst, dst_len, "fuera de rango [st=%u sig=%.2f amb=%.2f]",
                 m.range_status, m.signal_mcps, m.ambient_mcps);
    } else {
        snprintf(dst, dst_len, "%4u mm [st=%u sig=%.2f amb=%.2f]",
                 m.distance_mm, m.range_status, m.signal_mcps, m.ambient_mcps);
    }
}

static void tof_task(void *arg)
{
    (void)arg;

    init_tof_sensors();

    char buf1[64];
    char buf2[64];

    while (1) {
        if (!tof1.initialized && !tof2.initialized) {
            ESP_LOGW(TAG, "Sin sensores ToF detectados. Reintentando en 2 s...");
            vTaskDelay(pdMS_TO_TICKS(2000));
            init_tof_sensors();
            continue;
        }

        format_measurement(&tof1, buf1, sizeof(buf1));
        format_measurement(&tof2, buf2, sizeof(buf2));

        if (tof1.initialized && tof2.initialized) {
            ESP_LOGI(TAG, "ToF 1: %-20s | ToF 2: %s", buf1, buf2);
        } else if (tof1.initialized) {
            ESP_LOGI(TAG, "ToF 1: %s", buf1);
        } else {
            ESP_LOGI(TAG, "ToF 2: %s", buf2);
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Prueba VL53L0X (ESP-IDF + FreeRTOS) ===");

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));

    xTaskCreate(tof_task, "tof_task", 4096, NULL, 5, NULL);
}
