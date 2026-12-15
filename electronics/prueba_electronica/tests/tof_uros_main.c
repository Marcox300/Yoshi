#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include <std_msgs/msg/int32.h>
#include "vl53l0x.h"
#include "uros_helper.h"

static const char *TAG = "prueba_tof1";

// Pinout Sensor 1 coincidente con electronics/README.md
#define PIN_I2C_SDA     GPIO_NUM_21
#define PIN_I2C_SCL     GPIO_NUM_22
#define PIN_TOF1_XSHUT  GPIO_NUM_16  // RX2 (opcional si solo hay 1 sensor)

#define I2C_CLK_HZ      100000
#define TOF1_ALT_ADDR   0x30

static i2c_master_bus_handle_t i2c_bus = NULL;
static vl53l0x_t tof1;
static volatile int32_t s_latest_dist_mm = -1;

static rcl_ret_t tof_dist_pub_init(rcl_node_t *node, rcl_publisher_t *pub)
{
    return rclc_publisher_init_default(
        pub,
        node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "tof_distancia");
}

static rcl_ret_t tof_dist_pub_tick(rcl_publisher_t *pub)
{
    std_msgs__msg__Int32 msg;
    msg.data = s_latest_dist_mm;
    return rcl_publish(pub, &msg, NULL);
}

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
        ESP_LOGW(TAG, "  -> No se encontro ningun dispositivo I2C (revisa 3V3, GND, SDA=21, SCL=22)");
    }
}

static void init_tof1(void)
{
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << PIN_TOF1_XSHUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_cfg);

    // Reiniciar sensor 1 por XSHUT (y dejarlo activo en HIGH)
    gpio_set_level(PIN_TOF1_XSHUT, 0);
    vTaskDelay(pdMS_TO_TICKS(15));
    gpio_set_level(PIN_TOF1_XSHUT, 1);
    vTaskDelay(pdMS_TO_TICKS(15));

    if (vl53l0x_init(&tof1, i2c_bus, VL53L0X_DEFAULT_ADDR, I2C_CLK_HZ) == ESP_OK) {
        vl53l0x_configure_long_range(&tof1);
        uros_logf(TAG, "[OK] ToF 1 inicializado en 0x%02X (largo alcance)", VL53L0X_DEFAULT_ADDR);
    } else if (vl53l0x_init(&tof1, i2c_bus, TOF1_ALT_ADDR, I2C_CLK_HZ) == ESP_OK) {
        vl53l0x_configure_long_range(&tof1);
        uros_logf(TAG, "[OK] ToF 1 detectado en 0x%02X (largo alcance)", TOF1_ALT_ADDR);
    } else {
        ESP_LOGW(TAG, "[--] ToF 1 no detectado");
        i2c_scan_bus();
    }
}

static void read_and_format_measurement(vl53l0x_t *sensor, char *dst, size_t dst_len)
{
    if (!sensor->initialized) {
        s_latest_dist_mm = -1;
        snprintf(dst, dst_len, "no conectado");
        return;
    }

    vl53l0x_measurement_t m;
    esp_err_t err = vl53l0x_read_single(sensor, &m);
    if (err != ESP_OK) {
        s_latest_dist_mm = -1;
        snprintf(dst, dst_len, "ERR (%s)", esp_err_to_name(err));
    } else if (m.valid && m.distance_mm < 8190) {
        s_latest_dist_mm = (int32_t)m.distance_mm;
        snprintf(dst, dst_len, "%4u mm (%5.1f cm) [sig=%.2f amb=%.2f]",
                 m.distance_mm, m.distance_mm / 10.0f, m.signal_mcps, m.ambient_mcps);
    } else if (m.distance_mm >= 8190) {
        s_latest_dist_mm = -1;
        snprintf(dst, dst_len, "fuera de rango [st=%u sig=%.2f amb=%.2f]",
                 m.range_status, m.signal_mcps, m.ambient_mcps);
    } else {
        s_latest_dist_mm = (int32_t)m.distance_mm;
        snprintf(dst, dst_len, "%4u mm [st=%u sig=%.2f amb=%.2f]",
                 m.distance_mm, m.range_status, m.signal_mcps, m.ambient_mcps);
    }
}

static void tof_task(void *arg)
{
    (void)arg;

    init_tof1();

    char buf1[96];

    while (1) {
        if (!tof1.initialized) {
            s_latest_dist_mm = -1;
            uros_logf(TAG, "ToF 1 no detectado. Reintentando en 2 s...");
            vTaskDelay(pdMS_TO_TICKS(2000));
            init_tof1();
            continue;
        }

        read_and_format_measurement(&tof1, buf1, sizeof(buf1));
        uros_logf(TAG, "ToF 1: %s", buf1);

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Prueba VL53L0X + micro-ROS (Wi-Fi UDP) ===");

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

    uros_helper_cfg_t uros_cfg = {
        .node_name = "esp32_tof",
        .cmd_cb = NULL,
        .pub2_init_fn = tof_dist_pub_init,
        .pub2_tick_fn = tof_dist_pub_tick,
        .pub2_period_ms = 200,
    };
    uros_helper_start(&uros_cfg);
}
