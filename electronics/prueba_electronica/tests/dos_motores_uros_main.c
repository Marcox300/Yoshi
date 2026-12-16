#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <geometry_msgs/msg/twist.h>
#include "uros_helper.h"

static const char *TAG = "motores_uros";

/*
 * ============================================================================
 * PINOUT COMPLETO DE LA PRUEBA (UN UNICO DRIVER: TB6612FNG_1 - KiCad/Fritzing)
 * ============================================================================
 *
 * Alimentacion y habilitacion del driver unico TB6612FNG_1:
 *   - VM    -> +VBAT (6V bateria, por borna/rail de potencia)
 *   - VCC   -> 3V3 de la ESP32 (alimentacion logica)
 *   - STBY  -> 3V3 de la ESP32 (habilita Canal A y Canal B a la vez)
 *   - GND   -> GND comun (negativo bateria unido con GND de la ESP32)
 *
 * Motor 1: N20_1 Izquierdo -> Canal A de TB6612FNG_1
 *   - PWMA  -> D25 (GPIO 25)
 *   - AIN1  -> D26 (GPIO 26)
 *   - AIN2  -> D27 (GPIO 27)
 *   - AO1/A1-> Motor 1 M+ (cable motor 1)
 *   - AO2/A2-> Motor 1 M- (cable motor 2)
 *   - ENC VCC / GND -> 3V3 / GND
 *   - ENC A -> D32 (GPIO 32)
 *   - ENC B -> D33 (GPIO 33)
 *
 * Motor 2: N20_2 Derecho -> Canal B del MISMO TB6612FNG_1
 *   - PWMB  -> D18 (GPIO 18)
 *   - BIN1  -> D19 (GPIO 19)
 *   - BIN2  -> D23 (GPIO 23)
 *   - BO1/B1-> Motor 2 M+ (cable motor 1)
 *   - BO2/B2-> Motor 2 M- (cable motor 2)
 *   - ENC VCC / GND -> 3V3 / GND
 *   - ENC A -> D14 (GPIO 14)
 *   - ENC B -> D15 (GPIO 15)
 *
 * LED Estado micro-ROS (opcional):
 *   - D12 (GPIO 12) -> Resistencia 330 Ohm -> Anodo LED -> Catodo a GND
 *     (parpadea buscando agente en el PC, fijo al conectar)
 */

// Canal A (N20_1 - Izquierdo)
#define PIN_M1_PWM          GPIO_NUM_25
#define PIN_M1_IN1          GPIO_NUM_26
#define PIN_M1_IN2          GPIO_NUM_27
#define PIN_ENC1_A          GPIO_NUM_32
#define PIN_ENC1_B          GPIO_NUM_33

// Canal B (N20_2 - Derecho)
#define PIN_M2_PWM          GPIO_NUM_18
#define PIN_M2_IN1          GPIO_NUM_19
#define PIN_M2_IN2          GPIO_NUM_23
#define PIN_ENC2_A          GPIO_NUM_14
#define PIN_ENC2_B          GPIO_NUM_15

// Inversion por defecto si un motor esta cableado o montado en espejo.
// (Tambien se puede invertir en caliente pulsando '1' o '2' desde el PC).
#define M1_DEFAULT_INVERT   false
#define M2_DEFAULT_INVERT   false

// Configuracion PWM LEDC (20 kHz silencioso, 10 bits)
#define MOTOR_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_TIMER    LEDC_TIMER_0
#define MOTOR_LEDC_BITS     LEDC_TIMER_10_BIT
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_MAX_DUTY      ((1U << MOTOR_LEDC_BITS) - 1U)

#define M1_LEDC_CHANNEL     LEDC_CHANNEL_0
#define M2_LEDC_CHANNEL     LEDC_CHANNEL_1

// Limites hardware PCNT (con accum_count=true acumula en 32 bits)
#define PCNT_HIGH_LIMIT     10000
#define PCNT_LOW_LIMIT      -10000

// Seguridad: si en modo remoto pasan mas de 850 ms sin recibir /cmd_vel, parar motores
#define MOTOR_WATCHDOG_MS   850

typedef enum {
    MOTOR_CMD_DRIVE = 0,
    MOTOR_CMD_COAST,
    MOTOR_CMD_BRAKE,
} motor_action_t;

typedef struct {
    motor_action_t action;
    int left_pct;
    int right_pct;
    bool use_watchdog;
    const char *source;
} motor_cmd_t;

typedef struct {
    const char *name;
    gpio_num_t pin_pwm;
    gpio_num_t pin_in1;
    gpio_num_t pin_in2;
    ledc_channel_t ledc_ch;
    gpio_num_t pin_enc_a;
    gpio_num_t pin_enc_b;
    pcnt_unit_handle_t pcnt;
    volatile bool invert;
    volatile int current_pct;
    volatile int32_t ticks_per_sec;
} dual_motor_hw_t;

static dual_motor_hw_t s_motors[2] = {
    {
        .name        = "N20_1(Izq)",
        .pin_pwm     = PIN_M1_PWM,
        .pin_in1     = PIN_M1_IN1,
        .pin_in2     = PIN_M1_IN2,
        .ledc_ch     = M1_LEDC_CHANNEL,
        .pin_enc_a   = PIN_ENC1_A,
        .pin_enc_b   = PIN_ENC1_B,
        .pcnt        = NULL,
        .invert      = M1_DEFAULT_INVERT,
        .current_pct = 0,
        .ticks_per_sec = 0,
    },
    {
        .name        = "N20_2(Der)",
        .pin_pwm     = PIN_M2_PWM,
        .pin_in1     = PIN_M2_IN1,
        .pin_in2     = PIN_M2_IN2,
        .ledc_ch     = M2_LEDC_CHANNEL,
        .pin_enc_a   = PIN_ENC2_A,
        .pin_enc_b   = PIN_ENC2_B,
        .pcnt        = NULL,
        .invert      = M2_DEFAULT_INVERT,
        .current_pct = 0,
        .ticks_per_sec = 0,
    },
};

static QueueHandle_t s_motor_cmd_q = NULL;

static int clamp_pct(int val)
{
    if (val > 100) return 100;
    if (val < -100) return -100;
    return val;
}

static void encoder_unit_init(dual_motor_hw_t *m)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = PCNT_HIGH_LIMIT,
        .low_limit  = PCNT_LOW_LIMIT,
        .flags.accum_count = true,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &m->pcnt));

    pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = 1000,
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(m->pcnt, &filter_cfg));

    pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num  = m->pin_enc_a,
        .level_gpio_num = m->pin_enc_b,
    };
    pcnt_channel_handle_t chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(m->pcnt, &chan_a_cfg, &chan_a));

    pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num  = m->pin_enc_b,
        .level_gpio_num = m->pin_enc_a,
    };
    pcnt_channel_handle_t chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(m->pcnt, &chan_b_cfg, &chan_b));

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

    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(m->pcnt, PCNT_HIGH_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(m->pcnt, PCNT_LOW_LIMIT));

    ESP_ERROR_CHECK(pcnt_unit_enable(m->pcnt));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(m->pcnt));
    ESP_ERROR_CHECK(pcnt_unit_start(m->pcnt));
}

static int32_t encoder_get_ticks(int idx)
{
    if (idx < 0 || idx >= 2 || s_motors[idx].pcnt == NULL) {
        return 0;
    }
    int count = 0;
    pcnt_unit_get_count(s_motors[idx].pcnt, &count);
    return s_motors[idx].invert ? -(int32_t)count : (int32_t)count;
}

static void encoders_reset(void)
{
    for (int i = 0; i < 2; i++) {
        if (s_motors[i].pcnt != NULL) {
            pcnt_unit_clear_count(s_motors[i].pcnt);
        }
    }
    uros_logf(TAG, "Encoders N20_1 y N20_2 puestos a 0");
}

static void motors_hw_init(void)
{
    uint64_t dir_mask = (1ULL << PIN_M1_IN1) | (1ULL << PIN_M1_IN2) |
                        (1ULL << PIN_M2_IN1) | (1ULL << PIN_M2_IN2);

    gpio_config_t dir_cfg = {
        .pin_bit_mask = dir_mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&dir_cfg));

    gpio_set_level(PIN_M1_IN1, 0);
    gpio_set_level(PIN_M1_IN2, 0);
    gpio_set_level(PIN_M2_IN1, 0);
    gpio_set_level(PIN_M2_IN2, 0);

    ledc_timer_config_t timer_cfg = {
        .speed_mode      = MOTOR_LEDC_MODE,
        .duty_resolution = MOTOR_LEDC_BITS,
        .timer_num       = MOTOR_LEDC_TIMER,
        .freq_hz         = MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t ch_cfg = {
            .gpio_num   = s_motors[i].pin_pwm,
            .speed_mode = MOTOR_LEDC_MODE,
            .channel    = s_motors[i].ledc_ch,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = MOTOR_LEDC_TIMER,
            .duty       = 0,
            .hpoint     = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
        encoder_unit_init(&s_motors[i]);
    }
}

static void motor_apply_single_pwm(dual_motor_hw_t *m, int pct)
{
    pct = clamp_pct(pct);
    m->current_pct = pct;

    int hw_pct = m->invert ? -pct : pct;

    if (hw_pct == 0) {
        gpio_set_level(m->pin_in1, 0);
        gpio_set_level(m->pin_in2, 0);
        ledc_set_duty(MOTOR_LEDC_MODE, m->ledc_ch, 0);
        ledc_update_duty(MOTOR_LEDC_MODE, m->ledc_ch);
        return;
    }

    int abs_pct = (hw_pct > 0) ? hw_pct : -hw_pct;
    uint32_t duty = ((uint32_t)abs_pct * MOTOR_MAX_DUTY) / 100U;

    if (hw_pct > 0) {
        gpio_set_level(m->pin_in1, 1);
        gpio_set_level(m->pin_in2, 0);
    } else {
        gpio_set_level(m->pin_in1, 0);
        gpio_set_level(m->pin_in2, 1);
    }

    ledc_set_duty(MOTOR_LEDC_MODE, m->ledc_ch, duty);
    ledc_update_duty(MOTOR_LEDC_MODE, m->ledc_ch);
}

static void motor_apply_single_brake(dual_motor_hw_t *m)
{
    m->current_pct = 0;
    gpio_set_level(m->pin_in1, 1);
    gpio_set_level(m->pin_in2, 1);
    ledc_set_duty(MOTOR_LEDC_MODE, m->ledc_ch, 0);
    ledc_update_duty(MOTOR_LEDC_MODE, m->ledc_ch);
}

static const char *describe_motion(int l_pct, int r_pct)
{
    if (l_pct == 0 && r_pct == 0) return "PARADO";
    if (l_pct > 0 && r_pct > 0 && l_pct == r_pct) return "ADELANTE";
    if (l_pct < 0 && r_pct < 0 && l_pct == r_pct) return "ATRAS";
    if (l_pct < 0 && r_pct > 0) return "ROTAR IZQUIERDA";
    if (l_pct > 0 && r_pct < 0) return "ROTAR DERECHA";
    return "MIXTO";
}

static void enqueue_motor_cmd(motor_action_t action, int left_pct, int right_pct,
                              bool use_watchdog, const char *source)
{
    if (s_motor_cmd_q == NULL) {
        return;
    }
    motor_cmd_t cmd = {
        .action       = action,
        .left_pct     = clamp_pct(left_pct),
        .right_pct    = clamp_pct(right_pct),
        .use_watchdog = use_watchdog,
        .source       = source,
    };
    xQueueOverwrite(s_motor_cmd_q, &cmd);
}

// Tarea FreeRTOS dedicada al control de los dos motores + watchdog de seguridad
static void motor_ctrl_task(void *arg)
{
    (void)arg;
    int prev_l = 0;
    int prev_r = 0;
    motor_action_t prev_action = MOTOR_CMD_COAST;
    bool watchdog_active = false;
    int64_t last_cmd_us = 0;

    while (1) {
        motor_cmd_t cmd;
        if (xQueueReceive(s_motor_cmd_q, &cmd, pdMS_TO_TICKS(50)) == pdTRUE) {
            last_cmd_us = esp_timer_get_time();

            if (cmd.action == MOTOR_CMD_BRAKE) {
                watchdog_active = false;
                motor_apply_single_brake(&s_motors[0]);
                motor_apply_single_brake(&s_motors[1]);
                if (prev_action != MOTOR_CMD_BRAKE) {
                    uros_logf(TAG, "[%s] FRENO ACTIVO | Enc1=%ld Enc2=%ld",
                              cmd.source, (long)encoder_get_ticks(0), (long)encoder_get_ticks(1));
                }
                prev_l = 0;
                prev_r = 0;
                prev_action = MOTOR_CMD_BRAKE;
            } else if (cmd.action == MOTOR_CMD_COAST || (cmd.left_pct == 0 && cmd.right_pct == 0)) {
                watchdog_active = false;
                motor_apply_single_pwm(&s_motors[0], 0);
                motor_apply_single_pwm(&s_motors[1], 0);
                if (prev_l != 0 || prev_r != 0 || prev_action == MOTOR_CMD_BRAKE) {
                    uros_logf(TAG, "[%s] PARADO (coast) | Enc1=%ld Enc2=%ld",
                              cmd.source, (long)encoder_get_ticks(0), (long)encoder_get_ticks(1));
                }
                prev_l = 0;
                prev_r = 0;
                prev_action = MOTOR_CMD_COAST;
            } else {
                watchdog_active = cmd.use_watchdog;
                motor_apply_single_pwm(&s_motors[0], cmd.left_pct);
                motor_apply_single_pwm(&s_motors[1], cmd.right_pct);

                if (cmd.left_pct != prev_l || cmd.right_pct != prev_r || prev_action != MOTOR_CMD_DRIVE) {
                    uros_logf(TAG, "[%s] %s -> Izq=%+d%% Der=%+d%% | Enc1=%ld Enc2=%ld",
                              cmd.source,
                              describe_motion(cmd.left_pct, cmd.right_pct),
                              cmd.left_pct, cmd.right_pct,
                              (long)encoder_get_ticks(0), (long)encoder_get_ticks(1));
                }
                prev_l = cmd.left_pct;
                prev_r = cmd.right_pct;
                prev_action = MOTOR_CMD_DRIVE;
            }
        }

        if (watchdog_active) {
            int64_t elapsed_ms = (esp_timer_get_time() - last_cmd_us) / 1000;
            if (elapsed_ms > MOTOR_WATCHDOG_MS) {
                watchdog_active = false;
                motor_apply_single_pwm(&s_motors[0], 0);
                motor_apply_single_pwm(&s_motors[1], 0);
                prev_l = 0;
                prev_r = 0;
                prev_action = MOTOR_CMD_COAST;
                uros_logf(TAG, "[WATCHDOG] Sin /cmd_vel en %lld ms -> Motores PARADOS",
                          (long long)elapsed_ms);
            }
        }
    }
}

// Callback micro-ROS para /cmd_vel (geometry_msgs/msg/Twist)
// linear.x  > 0: Adelante (Flecha Arriba)  | linear.x  < 0: Atras (Flecha Abajo)
// angular.z > 0: Rotar Izq (Flecha Izq)    | angular.z < 0: Rotar Der (Flecha Der)
static void on_uros_twist(float linear_x, float angular_z)
{
    float scale = (fabsf(linear_x) > 1.5f || fabsf(angular_z) > 1.5f) ? 1.0f : 100.0f;
    float lin_pct = linear_x * scale;
    float ang_pct = angular_z * scale;

    float left_f  = lin_pct - ang_pct;
    float right_f = lin_pct + ang_pct;

    float max_abs = fmaxf(fabsf(left_f), fabsf(right_f));
    if (max_abs > 100.0f) {
        left_f  = (left_f * 100.0f) / max_abs;
        right_f = (right_f * 100.0f) / max_abs;
    }

    int left_pct  = (int)lroundf(left_f);
    int right_pct = (int)lroundf(right_f);

    if (abs(left_pct) < 3) left_pct = 0;
    if (abs(right_pct) < 3) right_pct = 0;

    enqueue_motor_cmd(MOTOR_CMD_DRIVE, left_pct, right_pct, true, "uROS");
}

// Callback micro-ROS para comandos auxiliares en /prueba/cmd (std_msgs/msg/String)
static void on_uros_cmd(const char *raw_cmd)
{
    while (*raw_cmd && isspace((unsigned char)*raw_cmd)) raw_cmd++;

    if (strcmp(raw_cmd, "stop") == 0 || strcmp(raw_cmd, "s") == 0) {
        enqueue_motor_cmd(MOTOR_CMD_COAST, 0, 0, false, "uROS");
    } else if (strcmp(raw_cmd, "brake") == 0 || strcmp(raw_cmd, "b") == 0) {
        enqueue_motor_cmd(MOTOR_CMD_BRAKE, 0, 0, false, "uROS");
    } else if (strcmp(raw_cmd, "zero") == 0 || strcmp(raw_cmd, "z") == 0) {
        encoders_reset();
    } else if (strcmp(raw_cmd, "inv1") == 0) {
        s_motors[0].invert = !s_motors[0].invert;
        uros_logf(TAG, "Inversion Motor 1 (%s) = %s",
                  s_motors[0].name, s_motors[0].invert ? "SI" : "NO");
    } else if (strcmp(raw_cmd, "inv2") == 0) {
        s_motors[1].invert = !s_motors[1].invert;
        uros_logf(TAG, "Inversion Motor 2 (%s) = %s",
                  s_motors[1].name, s_motors[1].invert ? "SI" : "NO");
    } else if (strncmp(raw_cmd, "tank ", 5) == 0) {
        int l = 0, r = 0;
        if (sscanf(raw_cmd + 5, "%d %d", &l, &r) == 2) {
            enqueue_motor_cmd(MOTOR_CMD_DRIVE, l, r, true, "uROS");
        }
    } else {
        uros_logf(TAG, "Comando desconocido en /prueba/cmd: '%s'", raw_cmd);
    }
}

static void on_uros_conn_change(bool connected)
{
    if (!connected) {
        enqueue_motor_cmd(MOTOR_CMD_COAST, 0, 0, false, "uROS-lost");
    }
}

// Segundo publisher micro-ROS: /motores/telemetria (geometry_msgs/msg/Twist)
//   linear.x  = ticks N20_1 (Izq)   | linear.y  = ticks N20_2 (Der)
//   linear.z  = ticks/s N20_1 (Izq) | angular.z = ticks/s N20_2 (Der)
//   angular.x = PWM% N20_1 (Izq)    | angular.y = PWM% N20_2 (Der)
static rcl_ret_t telemetria_pub_init(rcl_node_t *node, rcl_publisher_t *pub)
{
    return rclc_publisher_init_default(
        pub,
        node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "motores/telemetria");
}

static rcl_ret_t telemetria_pub_tick(rcl_publisher_t *pub)
{
    geometry_msgs__msg__Twist msg;
    memset(&msg, 0, sizeof(msg));
    msg.linear.x  = (double)encoder_get_ticks(0);
    msg.linear.y  = (double)encoder_get_ticks(1);
    msg.linear.z  = (double)s_motors[0].ticks_per_sec;
    msg.angular.x = (double)s_motors[0].current_pct;
    msg.angular.y = (double)s_motors[1].current_pct;
    msg.angular.z = (double)s_motors[1].ticks_per_sec;
    return rcl_publish(pub, &msg, NULL);
}

// Tarea FreeRTOS de monitorizacion de encoders
static void encoder_monitor_task(void *arg)
{
    (void)arg;
    int32_t prev_t1 = 0;
    int32_t prev_t2 = 0;
    int log_div = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(250));
        int32_t now1 = encoder_get_ticks(0);
        int32_t now2 = encoder_get_ticks(1);
        int32_t d1 = now1 - prev_t1;
        int32_t d2 = now2 - prev_t2;
        prev_t1 = now1;
        prev_t2 = now2;

        s_motors[0].ticks_per_sec = d1 * 4;
        s_motors[1].ticks_per_sec = d2 * 4;

        log_div++;
        if (log_div >= 4) { // cada 1 s si hay actividad
            log_div = 0;
            if (d1 != 0 || d2 != 0 || s_motors[0].current_pct != 0 || s_motors[1].current_pct != 0) {
                uros_logf(TAG, "[Estado] Izq=%+4d%% (%ld t, %+ld t/s) | Der=%+4d%% (%ld t, %+ld t/s)",
                          s_motors[0].current_pct, (long)now1, (long)s_motors[0].ticks_per_sec,
                          s_motors[1].current_pct, (long)now2, (long)s_motors[1].ticks_per_sec);
            }
        }
    }
}

// Consola local opcional por USB (UART0): tambien acepta flechas y s/b/z/1/2
static void console_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));

    int local_speed = 60;
    int esc_state = 0;

    ESP_LOGI(TAG, "Consola USB activa: Flechas=mover, Espacio/s=parar, b=freno, +/-=vel, 1/2=invertir, z=reset enc");

    while (1) {
        uint8_t ch = 0;
        int len = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100));
        if (len <= 0) {
            continue;
        }

        if (esc_state == 0 && ch == 0x1B) {
            esc_state = 1;
            continue;
        } else if (esc_state == 1) {
            esc_state = (ch == '[') ? 2 : 0;
            continue;
        } else if (esc_state == 2) {
            esc_state = 0;
            if (ch == 'A') { // Flecha Arriba
                enqueue_motor_cmd(MOTOR_CMD_DRIVE, local_speed, local_speed, false, "USB");
            } else if (ch == 'B') { // Flecha Abajo
                enqueue_motor_cmd(MOTOR_CMD_DRIVE, -local_speed, -local_speed, false, "USB");
            } else if (ch == 'D') { // Flecha Izquierda
                enqueue_motor_cmd(MOTOR_CMD_DRIVE, -local_speed, local_speed, false, "USB");
            } else if (ch == 'C') { // Flecha Derecha
                enqueue_motor_cmd(MOTOR_CMD_DRIVE, local_speed, -local_speed, false, "USB");
            }
            continue;
        }

        if (ch == ' ' || ch == 's' || ch == 'S' || ch == '0') {
            enqueue_motor_cmd(MOTOR_CMD_COAST, 0, 0, false, "USB");
        } else if (ch == 'b' || ch == 'B') {
            enqueue_motor_cmd(MOTOR_CMD_BRAKE, 0, 0, false, "USB");
        } else if (ch == 'z' || ch == 'Z') {
            encoders_reset();
        } else if (ch == '1') {
            on_uros_cmd("inv1");
        } else if (ch == '2') {
            on_uros_cmd("inv2");
        } else if (ch == '+' || ch == '=') {
            local_speed = clamp_pct(local_speed + 10);
            if (local_speed < 10) local_speed = 10;
            ESP_LOGI(TAG, "[USB] Velocidad = %d%%", local_speed);
        } else if (ch == '-') {
            local_speed = clamp_pct(local_speed - 10);
            if (local_speed < 10) local_speed = 10;
            ESP_LOGI(TAG, "[USB] Velocidad = %d%%", local_speed);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Control Remoto 2 Motores en 1 solo Driver TB6612FNG_1 (FreeRTOS + micro-ROS) ===");
    ESP_LOGI(TAG, "TB6612FNG_1 Canal A (N20_1 Izq): PWMA=GPIO%d, AIN1=GPIO%d, AIN2=GPIO%d -> AO1/AO2 | Enc A=GPIO%d, B=GPIO%d",
             PIN_M1_PWM, PIN_M1_IN1, PIN_M1_IN2, PIN_ENC1_A, PIN_ENC1_B);
    ESP_LOGI(TAG, "TB6612FNG_1 Canal B (N20_2 Der): PWMB=GPIO%d, BIN1=GPIO%d, BIN2=GPIO%d -> BO1/BO2 | Enc A=GPIO%d, B=GPIO%d",
             PIN_M2_PWM, PIN_M2_IN1, PIN_M2_IN2, PIN_ENC2_A, PIN_ENC2_B);

    s_motor_cmd_q = xQueueCreate(1, sizeof(motor_cmd_t));
    motors_hw_init();

    xTaskCreate(motor_ctrl_task, "motor_ctrl", 4096, NULL, 6, NULL);
    xTaskCreate(encoder_monitor_task, "enc_mon", 3072, NULL, 4, NULL);
    xTaskCreate(console_task, "usb_console", 4096, NULL, 4, NULL);

    uros_helper_cfg_t uros_cfg = {
        .node_name      = "esp32_motores",
        .cmd_cb         = on_uros_cmd,
        .twist_topic    = "cmd_vel",
        .twist_cb       = on_uros_twist,
        .conn_cb        = on_uros_conn_change,
        .pub2_init_fn   = telemetria_pub_init,
        .pub2_tick_fn   = telemetria_pub_tick,
        .pub2_period_ms = 100,
    };
    uros_helper_start(&uros_cfg);
}
