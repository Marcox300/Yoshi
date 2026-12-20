#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vl53l0x.h"

static const char *TAG = "prueba_i2c_bus";

#define PIN_I2C_SDA GPIO_NUM_32
#define PIN_I2C_SCL GPIO_NUM_22
#define PIN_TOF_IZQ_XSHUT GPIO_NUM_16
#define PIN_TOF_DER_XSHUT GPIO_NUM_17
#define I2C_HZ 100000
#define ADDR_TOF_IZQ 0x30
#define ADDR_TOF_DER 0x31

static i2c_master_bus_handle_t s_bus;
static vl53l0x_t s_tof_izq;
static vl53l0x_t s_tof_der;

static bool probe(uint8_t addr, const char *name)
{
    esp_err_t err = i2c_master_probe(s_bus, addr, 100);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "OK  %-18s encontrado en 0x%02X", name, addr);
        return true;
    }
    ESP_LOGW(TAG, "--  %-18s no responde en 0x%02X (%s)",
             name, addr, esp_err_to_name(err));
    return false;
}

static bool init_tof(vl53l0x_t *tof, gpio_num_t xshut, uint8_t address,
                     const char *name)
{
    gpio_set_level(xshut, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    esp_err_t err = vl53l0x_init(tof, s_bus, VL53L0X_DEFAULT_ADDR, I2C_HZ);
    if (err == ESP_OK) err = vl53l0x_configure_long_range(tof);
    if (err == ESP_OK) err = vl53l0x_set_address(tof, address);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s no inicializado: %s", name, esp_err_to_name(err));
        gpio_set_level(xshut, 0);
        return false;
    }
    ESP_LOGI(TAG, "%s listo en 0x%02X", name, address);
    return true;
}

static void check_gy85(void)
{
    ESP_LOGI(TAG, "Comprobando chips de la GY-85 en el mismo bus:");
    bool acc = probe(0x53, "ADXL345 accel") || probe(0x1D, "ADXL345 accel");
    bool gyro = probe(0x68, "ITG-3205 gyro") || probe(0x69, "ITG-3205 gyro");
    bool mag = probe(0x1E, "HMC5883 mag") || probe(0x0D, "QMC5883 mag");
    if (!acc && !gyro && !mag) {
        ESP_LOGE(TAG, "No responde ningun chip GY-85 en este bus compartido");
    }
}

static void read_tof(vl53l0x_t *tof, const char *name)
{
    if (!tof->initialized) return;
    vl53l0x_measurement_t m;
    esp_err_t err = vl53l0x_read_single(tof, &m);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s lectura fallo: %s", name, esp_err_to_name(err));
    } else if (m.valid) {
        ESP_LOGI(TAG, "%s: %u mm", name, m.distance_mm);
    } else {
        ESP_LOGW(TAG, "%s: lectura invalida, status=%u", name, m.range_status);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Prueba conjunta I2C, sin motores ni micro-ROS");
    ESP_LOGI(TAG, "Conexiones: SDA=GPIO32, SCL=GPIO22, 100 kHz");

    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &s_bus));

    gpio_config_t xshut_cfg = {
        .pin_bit_mask = (1ULL << PIN_TOF_IZQ_XSHUT) | (1ULL << PIN_TOF_DER_XSHUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&xshut_cfg));
    gpio_set_level(PIN_TOF_IZQ_XSHUT, 0);
    gpio_set_level(PIN_TOF_DER_XSHUT, 0);
    vTaskDelay(pdMS_TO_TICKS(30));

    bool left_ok = init_tof(&s_tof_izq, PIN_TOF_IZQ_XSHUT, ADDR_TOF_IZQ,
                            "ToF izquierdo");
    bool right_ok = init_tof(&s_tof_der, PIN_TOF_DER_XSHUT, ADDR_TOF_DER,
                             "ToF derecho");

    probe(ADDR_TOF_IZQ, "ToF izquierdo");
    probe(ADDR_TOF_DER, "ToF derecho");
    check_gy85();

    ESP_LOGI(TAG, "Resultado init ToF: izq=%s der=%s",
             left_ok ? "OK" : "FALLO", right_ok ? "OK" : "FALLO");
    while (1) {
        read_tof(&s_tof_izq, "ToF izq");
        read_tof(&s_tof_der, "ToF der");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
