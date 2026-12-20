#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_log.h"

static const char *TAG = "prueba_n20";

// Pinout coincidente con electronics/README.md (TB6612FNG_1 - Canal A: Motor N20_1)
#define PIN_MOTOR_PWM       GPIO_NUM_21   // D21 -> PWMA
#define PIN_MOTOR_IN1       GPIO_NUM_26   // D26 -> AIN1
#define PIN_MOTOR_IN2       GPIO_NUM_27   // D27 -> AIN2

// Encoder del N20_1 (coincidente con Montaje.kicad_pcb y Fritzing: D32 y D33)
// Opcional para la prueba: si no conectas el encoder, el motor funciona igual (ticks = 0)
#define PIN_ENC_A           GPIO_NUM_32   // D32 -> C1 / Fase A del encoder
#define PIN_ENC_B           GPIO_NUM_33   // D33 -> C2 / Fase B del encoder

// PWM de 20 kHz (silencioso, por encima del rango audible)
#define MOTOR_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_TIMER    LEDC_TIMER_0
#define MOTOR_LEDC_CHANNEL  LEDC_CHANNEL_0
#define MOTOR_LEDC_BITS     LEDC_TIMER_10_BIT
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_MAX_DUTY      ((1U << MOTOR_LEDC_BITS) - 1U)

// Limites del contador hardware PCNT (con accum_count=true acumula en 32 bits)
#define PCNT_HIGH_LIMIT     10000
#define PCNT_LOW_LIMIT      -10000

// Arranque automatico del motor al encender (util para probar con bateria sin USB)
#define MOTOR_START_PCT      30
#define MOTOR_START_DELAY_MS 3000

static pcnt_unit_handle_t pcnt_unit = NULL;
static int current_speed_pct = 0;
static volatile bool manual_cmd_received = false;

static void encoder_init(void)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = PCNT_HIGH_LIMIT,
        .low_limit  = PCNT_LOW_LIMIT,
        .flags.accum_count = true,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &pcnt_unit));

    pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = 1000,
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit, &filter_cfg));

    pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num  = PIN_ENC_A,
        .level_gpio_num = PIN_ENC_B,
    };
    pcnt_channel_handle_t chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_a_cfg, &chan_a));

    pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num  = PIN_ENC_B,
        .level_gpio_num = PIN_ENC_A,
    };
    pcnt_channel_handle_t chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_b_cfg, &chan_b));

    // Decodificacion en cuadratura x4
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_a,
                                                 PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_a,
                                                  PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_b,
                                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                 PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_b,
                                                  PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit, PCNT_HIGH_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit, PCNT_LOW_LIMIT));

    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));
}

static int32_t encoder_get_ticks(void)
{
    int count = 0;
    pcnt_unit_get_count(pcnt_unit, &count);
    return (int32_t)count;
}

static void encoder_reset(void)
{
    pcnt_unit_clear_count(pcnt_unit);
    ESP_LOGI(TAG, "Encoder puesto a 0");
}

static void motor_init(void)
{
    gpio_config_t dir_cfg = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_IN1) | (1ULL << PIN_MOTOR_IN2),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&dir_cfg));
    gpio_set_level(PIN_MOTOR_IN1, 0);
    gpio_set_level(PIN_MOTOR_IN2, 0);

    ledc_timer_config_t timer_cfg = {
        .speed_mode      = MOTOR_LEDC_MODE,
        .duty_resolution = MOTOR_LEDC_BITS,
        .timer_num       = MOTOR_LEDC_TIMER,
        .freq_hz         = MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = PIN_MOTOR_PWM,
        .speed_mode = MOTOR_LEDC_MODE,
        .channel    = MOTOR_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = MOTOR_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
}

static void motor_set_pwm_pct(int pct)
{
    if (pct > 100) pct = 100;
    if (pct < -100) pct = -100;
    current_speed_pct = pct;

    if (pct == 0) {
        // Parada libre (coast)
        gpio_set_level(PIN_MOTOR_IN1, 0);
        gpio_set_level(PIN_MOTOR_IN2, 0);
        ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL, 0);
        ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL);
        ESP_LOGI(TAG, "Motor PARADO (coast) | Encoder=%ld ticks", (long)encoder_get_ticks());
        return;
    }

    int abs_pct = (pct > 0) ? pct : -pct;
    uint32_t duty = ((uint32_t)abs_pct * MOTOR_MAX_DUTY) / 100U;

    if (pct > 0) {
        gpio_set_level(PIN_MOTOR_IN1, 1);
        gpio_set_level(PIN_MOTOR_IN2, 0);
    } else {
        gpio_set_level(PIN_MOTOR_IN1, 0);
        gpio_set_level(PIN_MOTOR_IN2, 1);
    }

    ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL, duty);
    ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL);

    ESP_LOGI(TAG, "Motor N20 -> %+d%% (%s, duty=%lu/%u) | Encoder=%ld ticks",
             pct, (pct > 0) ? "ADELANTE" : "ATRAS",
             (unsigned long)duty, MOTOR_MAX_DUTY,
             (long)encoder_get_ticks());
}

static void motor_brake(void)
{
    current_speed_pct = 0;
    gpio_set_level(PIN_MOTOR_IN1, 1);
    gpio_set_level(PIN_MOTOR_IN2, 1);
    ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL, 0);
    ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CHANNEL);
    ESP_LOGI(TAG, "Motor FRENO ACTIVO (short brake) | Encoder=%ld ticks", (long)encoder_get_ticks());
}

static void run_auto_test(void)
{
    ESP_LOGI(TAG, "=== Secuencia automatica de prueba N20 ===");
    int32_t t0 = encoder_get_ticks();

    motor_set_pwm_pct(40);
    vTaskDelay(pdMS_TO_TICKS(1500));
    motor_set_pwm_pct(75);
    vTaskDelay(pdMS_TO_TICKS(1500));
    int32_t t1 = encoder_get_ticks();
    ESP_LOGI(TAG, "Delta adelante: %+ld ticks", (long)(t1 - t0));

    motor_brake();
    vTaskDelay(pdMS_TO_TICKS(1000));

    motor_set_pwm_pct(-40);
    vTaskDelay(pdMS_TO_TICKS(1500));
    motor_set_pwm_pct(-75);
    vTaskDelay(pdMS_TO_TICKS(1500));
    int32_t t2 = encoder_get_ticks();
    ESP_LOGI(TAG, "Delta atras: %+ld ticks", (long)(t2 - t1));

    motor_set_pwm_pct(0);
    ESP_LOGI(TAG, "=== Secuencia terminada ===");
}

static void encoder_monitor_task(void *arg)
{
    (void)arg;
    int32_t prev_ticks = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(500));
        int32_t now = encoder_get_ticks();
        int32_t delta = now - prev_ticks;
        if (delta != 0 || current_speed_pct != 0) {
            ESP_LOGI(TAG, "[Estado] PWM=%+4d%% | Encoder=%ld ticks (%+ld ticks/s)",
                     current_speed_pct, (long)now, (long)(delta * 2));
            prev_ticks = now;
        }
    }
}

static void print_prompt(void)
{
    printf("\nComando (-100..100=velocidad%%, 0/s=parar, b=frenar, t=test auto, z=reset enc): ");
    fflush(stdout);
}

static void console_task(void *arg)
{
    (void)arg;

    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));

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

        if (ch == '\n' && prev_ch == '\r') {
            prev_ch = ch;
            continue;
        }
        prev_ch = ch;

        if (ch == '\r' || ch == '\n') {
            printf("\n");
            fflush(stdout);

            line[idx] = '\0';
            idx = 0;

            char *p = line;
            while (*p && isspace((unsigned char)*p)) p++;

            if (*p == '\0') {
                print_prompt();
                continue;
            }

            manual_cmd_received = true;

            if (strcmp(p, "s") == 0 || strcmp(p, "stop") == 0) {
                motor_set_pwm_pct(0);
            } else if (strcmp(p, "b") == 0 || strcmp(p, "brake") == 0) {
                motor_brake();
            } else if (strcmp(p, "t") == 0 || strcmp(p, "test") == 0) {
                run_auto_test();
            } else if (strcmp(p, "z") == 0 || strcmp(p, "zero") == 0) {
                encoder_reset();
            } else {
                char *endptr = NULL;
                long val = strtol(p, &endptr, 10);
                while (*endptr && isspace((unsigned char)*endptr)) endptr++;

                if (*endptr != '\0' || val < -100 || val > 100) {
                    ESP_LOGW(TAG, "Comando invalido '%s'. Usa -100..100, s, b, t o z.", p);
                } else {
                    motor_set_pwm_pct((int)val);
                }
            }

            print_prompt();
        } else if (ch == '\b' || ch == 0x7F) {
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
    ESP_LOGI(TAG, "=== Prueba Motor N20 + TB6612FNG + Encoder (ESP-IDF + FreeRTOS) ===");
    ESP_LOGI(TAG, "Driver TB6612FNG_1 (Canal A): PWMA=GPIO%d, AIN1=GPIO%d, AIN2=GPIO%d",
             PIN_MOTOR_PWM, PIN_MOTOR_IN1, PIN_MOTOR_IN2);
    ESP_LOGI(TAG, "Encoder (opcional): A=GPIO%d (D32), B=GPIO%d (D33)",
             PIN_ENC_A, PIN_ENC_B);

    motor_init();
    encoder_init();
    motor_set_pwm_pct(0);

    xTaskCreate(encoder_monitor_task, "enc_mon", 3072, NULL, 4, NULL);
    xTaskCreate(console_task, "motor_console", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Arranque automatico al %d%% en %d ms", MOTOR_START_PCT, MOTOR_START_DELAY_MS);
    vTaskDelay(pdMS_TO_TICKS(MOTOR_START_DELAY_MS));
    if (!manual_cmd_received) {
        motor_set_pwm_pct(MOTOR_START_PCT);
    }
}
