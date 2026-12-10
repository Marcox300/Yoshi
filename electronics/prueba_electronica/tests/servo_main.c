#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_log.h"

static const char *TAG = "prueba_servo";

// Pinout coincidente con electronics/README.md
#define PIN_SERVO           GPIO_NUM_13

// Parametros PWM para micro servo SG90 (50 Hz, 500-2400 us)
#define SERVO_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER    LEDC_TIMER_0
#define SERVO_LEDC_CHANNEL  LEDC_CHANNEL_0
#define SERVO_LEDC_BITS     LEDC_TIMER_14_BIT
#define SERVO_FREQ_HZ       50
#define SERVO_PERIOD_US     20000U
#define SERVO_MIN_US        500U
#define SERVO_MAX_US        2400U
#define SERVO_MIN_DEG       0
#define SERVO_MAX_DEG       180

static void servo_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_LEDC_BITS,
        .timer_num       = SERVO_LEDC_TIMER,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = PIN_SERVO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
}

static void servo_set_angle(int deg)
{
    if (deg < SERVO_MIN_DEG) deg = SERVO_MIN_DEG;
    if (deg > SERVO_MAX_DEG) deg = SERVO_MAX_DEG;

    uint32_t pulse_us = SERVO_MIN_US +
                        ((uint32_t)deg * (SERVO_MAX_US - SERVO_MIN_US)) / 180U;
    uint32_t max_duty = (1U << SERVO_LEDC_BITS) - 1U;
    uint32_t duty     = (pulse_us * max_duty) / SERVO_PERIOD_US;

    ESP_ERROR_CHECK(ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL));

    ESP_LOGI(TAG, "SG90 -> %d grados (pulso %lu us)", deg, (unsigned long)pulse_us);
}

static void print_prompt(void)
{
    printf("\nIntroduce angulo (0-180) o 'sweep' para barrido y pulsa Enter: ");
    fflush(stdout);
}

static void servo_console_task(void *arg)
{
    (void)arg;

    // Instalar driver UART0 solo con buffer RX para leer sin bloquear el WDT
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));

    servo_init();
    servo_set_angle(90);

    char line[32];
    size_t idx = 0;
    uint8_t prev_ch = 0;

    print_prompt();

    while (1) {
        uint8_t ch = 0;
        int len = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100));
        if (len <= 0) {
            continue;
        }

        // Ignorar '\n' inmediatamente despues de '\r' (CRLF)
        if (ch == '\n' && prev_ch == '\r') {
            prev_ch = ch;
            continue;
        }
        prev_ch = ch;

        // Enter (\r o \n)
        if (ch == '\r' || ch == '\n') {
            printf("\n");
            fflush(stdout);

            line[idx] = '\0';
            idx = 0;

            // Quitar espacios iniciales
            char *p = line;
            while (*p && isspace((unsigned char)*p)) {
                p++;
            }

            if (*p == '\0') {
                print_prompt();
                continue;
            }

            if (strcmp(p, "sweep") == 0) {
                ESP_LOGI(TAG, "Ejecutando barrido 0 -> 90 -> 180 -> 90...");
                servo_set_angle(0);   vTaskDelay(pdMS_TO_TICKS(700));
                servo_set_angle(90);  vTaskDelay(pdMS_TO_TICKS(700));
                servo_set_angle(180); vTaskDelay(pdMS_TO_TICKS(700));
                servo_set_angle(90);
            } else {
                char *endptr = NULL;
                long val = strtol(p, &endptr, 10);
                while (*endptr && isspace((unsigned char)*endptr)) {
                    endptr++;
                }

                if (*endptr != '\0' || val < SERVO_MIN_DEG || val > SERVO_MAX_DEG) {
                    ESP_LOGW(TAG, "Valor invalido '%s'. Escribe un numero entre 0 y 180.", p);
                } else {
                    servo_set_angle((int)val);
                }
            }

            print_prompt();
        } else if (ch == '\b' || ch == 0x7F) {
            // Backspace / Delete
            if (idx > 0) {
                idx--;
                printf("\b \b");
                fflush(stdout);
            }
        } else if (isprint(ch) && idx < sizeof(line) - 1) {
            line[idx++] = (char)ch;
            putchar(ch);
            fflush(stdout);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Prueba Micro Servo SG90 (ESP-IDF + FreeRTOS, GPIO %d) ===", PIN_SERVO);
    xTaskCreate(servo_console_task, "servo_console_task", 4096, NULL, 5, NULL);
}
