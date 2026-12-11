#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "prueba_switch";

// Para prueba rapida con 2 cables (sin resistencia externa): GPIO 19 con pull-up interno.
// En el montaje final (electronics/README.md) va en GPIO 34 con pull-up externo de 4.7 kOhm
// porque GPIO 34 NO tiene pull-up interno.
#define PIN_SWITCH      GPIO_NUM_19
#define DEBOUNCE_MS     20

static void switch_task(void *arg)
{
    (void)arg;

    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << PIN_SWITCH),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_cfg));

    // Con pull-up activo: nivel 0 (LOW) = cerrado a GND (PULSADO si usas C y NO)
    bool last_state = (gpio_get_level(PIN_SWITCH) == 0);
    uint32_t press_count = 0;

    ESP_LOGI(TAG, "Estado inicial en GPIO %d: %s",
             PIN_SWITCH,
             last_state ? "PULSADO (LOW) - si no lo estas tocando, revisa si usaste NC en vez de NO"
                        : "SUELTO (HIGH)");
    ESP_LOGI(TAG, "Pulsa y suelta la palanca del KW12-3 para comprobarlo...");

    while (1) {
        bool raw_state = (gpio_get_level(PIN_SWITCH) == 0);
        if (raw_state != last_state) {
            vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));
            bool stable_state = (gpio_get_level(PIN_SWITCH) == 0);
            if (stable_state != last_state) {
                last_state = stable_state;
                if (last_state) {
                    press_count++;
                    ESP_LOGI(TAG, ">>> PULSADO  (LOW)  [total pulsaciones: %lu]",
                             (unsigned long)press_count);
                } else {
                    ESP_LOGI(TAG, "    SUELTO   (HIGH)");
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Prueba Final de Carrera KW12-3 (ESP-IDF + FreeRTOS, GPIO %d) ===", PIN_SWITCH);
    xTaskCreate(switch_task, "switch_task", 2048, NULL, 5, NULL);
}
