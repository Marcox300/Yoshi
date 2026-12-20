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
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <geometry_msgs/msg/twist.h>
#include "uros_helper.h"
#include "vl53l0x.h"

static const char *TAG = "motores_uros";

/*
 * ============================================================================
 * PINOUT COMPLETO SEGUN DIAGRAMA FRITZING / KICAD (2 DRIVERS + 4 MOTORES)
 * ============================================================================
 *
 * 1) TB6612FNG_1 (Driver izquierdo en el diagrama -> 2 motores N20):
 *    - VM    -> +VBAT 6V (cable en Y directo desde switch/fusible bateria)
 *    - VCC   -> 3V3 de la ESP32 (rail rojo inferior protoboard)
 *    - STBY  -> 3V3 de la ESP32 (rail rojo inferior protoboard)
 *    - GND   -> GND comun (cable en Y al negativo bateria + GND protoboard/ESP32)
 *
 *    * Motor 1: N20_1 Izquierdo -> Canal A de TB6612FNG_1
 *      - PWMA  -> D21 (GPIO 21)
 *      - AIN1  -> D26 (GPIO 26)
 *      - AIN2  -> D27 (GPIO 27)
 *      - AO1/AO2 -> Motor N20_1 (M+ / M-)
 *      - ITR9608 (una salida de pulsos): LED pin 1/anodo -> 3V3 mediante 330 Ohm;
 *        pin 2/catodo -> GND; fototransistor pin 4/emisor -> GND;
 *        pin 3/colector -> GPIO34 y pull-up externo de 10 kOhm a 3V3.
 *
 *    * Motor 2: N20_2 Derecho -> Canal B de TB6612FNG_1
 *      - PWMB  -> D18 (GPIO 18)
 *      - BIN1  -> D19 (GPIO 19)
 *      - BIN2  -> D23 (GPIO 23)
 *      - BO1/BO2 -> Motor N20_2 (M+ / M-)
 *      - ITR9608 (una salida de pulsos): LED pin 1/anodo -> 3V3 mediante 330 Ohm;
 *        pin 2/catodo -> GND; fototransistor pin 4/emisor -> GND;
 *        pin 3/colector -> GPIO36/VP y pull-up externo de 10 kOhm a 3V3.
 *
 * 2) TB6612FNG_2 (Driver derecho en el diagrama -> Motor JGA25-370 Winch):
 *    - VM    -> +VBAT 6V (cable en Y directo desde switch/fusible bateria)
 *    - VCC   -> 3V3 de la ESP32 (rail rojo inferior protoboard)
 *    - STBY  -> 3V3 de la ESP32 (rail rojo inferior protoboard)
 *    - GND   -> GND comun (cable en Y al negativo bateria + GND protoboard/ESP32)
 *
 *    * Motor 3: JGA25-370 Winch -> Canal A de TB6612FNG_2 (o A+B en paralelo)
 *      - PWMA  -> D4  (GPIO 4)
 *      - AIN1  -> D5  (GPIO 5)
 *      - AIN2  -> D2  (GPIO 2)
 *      - AO1/AO2 -> Motor JGA25-370 (M+ / M-)
 *      - Sin encoder conectado.
 *
 * 3) Motor 4: Micro Servo SG90:
 *    - VCC (rojo)        -> Rail 5V regulado (salida OUT+ 5V del Mini 360)
 *    - GND (marron/negro)-> GND comun (protoboard / OUT- Mini 360 / ESP32)
 *    - PWM (naranja/am.) -> D13 (GPIO 13)
 *
 * 4) LEDs de estado del robot:
 *    - GPIO33 -> Resistencia 330 Ohm -> Anodo LED marcha -> Catodo a GND
 *      (fijo al avanzar/retroceder; parpadea al girar; apagado en reposo)
 *    - GPIO14 -> Resistencia 330 Ohm -> Anodo LED encendido -> Catodo a GND
 *      (se activa al iniciar la aplicacion ESP32)
 * 5) LED Estado micro-ROS (opcional, separado):
 *    - D12 (GPIO 12) -> Resistencia 330 Ohm -> Anodo LED -> Catodo a GND
 */

// --- Driver 1 (TB6612FNG_1): Canal A -> N20_1 (Izquierdo) ---
#define PIN_M1_PWM          GPIO_NUM_21
#define PIN_M1_IN1          GPIO_NUM_26
#define PIN_M1_IN2          GPIO_NUM_27

// --- Driver 1 (TB6612FNG_1): Canal B -> N20_2 (Derecho) ---
#define PIN_M2_PWM          GPIO_NUM_18
#define PIN_M2_IN1          GPIO_NUM_19
#define PIN_M2_IN2          GPIO_NUM_23
#define PIN_ENC_L           GPIO_NUM_34  // ITR9608 rueda izquierda: colector, pulsos
#define PIN_ENC_R           GPIO_NUM_36  // ITR9608 rueda derecha: colector, pulsos

// --- Driver 2 (TB6612FNG_2): Canal A -> JGA25-370 (Winch) ---
#define PIN_M3_PWM          GPIO_NUM_4
#define PIN_M3_IN1          GPIO_NUM_5
#define PIN_M3_IN2          GPIO_NUM_2
// El ITR9608 es de un canal: cuenta pulsos, no detecta por sí solo el sentido.
// La salida es colector abierto; usa pull-up externo de 10 kOhm a 3V3.
#define PIN_LED_MARCHA      GPIO_NUM_33
#define PIN_LED_POWER       GPIO_NUM_14

// --- Micro Servo SG90 ---
#define PIN_SERVO           GPIO_NUM_13

// Sensores compartiendo I2C. Cada VL53L0X arranca en 0x29 y se reasigna con XSHUT.
#define PIN_I2C_SDA         GPIO_NUM_32
#define PIN_I2C_SCL         GPIO_NUM_22
#define PIN_TOF_IZQ_XSHUT   GPIO_NUM_16
#define PIN_TOF_DER_XSHUT   GPIO_NUM_17
#define TOF_IZQ_ADDR        0x30
#define TOF_DER_ADDR        0x31
#define SENSOR_I2C_HZ       100000
#define SENSOR_I2C_TIMEOUT  100

// Chips de la placa GY-85 (no es una GY-521/MPU6050).
#define ADXL345_ADDR_1      0x53
#define ADXL345_ADDR_2      0x1D
#define ITG3205_ADDR_1      0x68
#define ITG3205_ADDR_2      0x69
#define HMC5883_ADDR        0x1E
#define QMC5883_ADDR        0x0D

// Inversion por defecto si algun motor DC esta cableado en espejo
// (Tambien se puede invertir en caliente con '1', '2' o '3' desde el PC/USB)
#define M1_DEFAULT_INVERT   false
#define M2_DEFAULT_INVERT   false
#define M3_DEFAULT_INVERT   false

#define NUM_DC_MOTORS       3
#define IDX_N20_L           0
#define IDX_N20_R           1
#define IDX_JGA25           2

// Configuracion PWM LEDC para los 3 motores DC (Timer 0: 20 kHz silencioso, 10 bits)
#define MOTOR_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_TIMER    LEDC_TIMER_0
#define MOTOR_LEDC_BITS     LEDC_TIMER_10_BIT
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_MAX_DUTY      ((1U << MOTOR_LEDC_BITS) - 1U)

#define M1_LEDC_CHANNEL     LEDC_CHANNEL_0
#define M2_LEDC_CHANNEL     LEDC_CHANNEL_1
#define M3_LEDC_CHANNEL     LEDC_CHANNEL_2

// Configuracion PWM LEDC independiente para el Servo SG90 (Timer 1: 50 Hz, 14 bits)
#define SERVO_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER    LEDC_TIMER_1
#define SERVO_LEDC_CHANNEL  LEDC_CHANNEL_3
#define SERVO_LEDC_BITS     LEDC_TIMER_14_BIT
#define SERVO_FREQ_HZ       50
#define SERVO_PERIOD_US     20000U
#define SERVO_MIN_US        500U
#define SERVO_MAX_US        2400U
#define SERVO_MIN_DEG       0
#define SERVO_MAX_DEG       180
#define SERVO_INIT_DEG      90
#define SERVO_OFF_CODE      999

// Limites hardware PCNT (con accum_count=true acumula en 32 bits)
#define PCNT_HIGH_LIMIT     10000
#define PCNT_LOW_LIMIT      -10000

// Seguridad: si en modo remoto pasan mas de 850 ms sin recibir /cmd_vel, parar motores DC
#define MOTOR_WATCHDOG_MS   850

typedef enum {
    MOTOR_CMD_DRIVE_ALL = 0,
    MOTOR_CMD_DRIVE_N20,
    MOTOR_CMD_DRIVE_WINCH,
    MOTOR_CMD_BRAKE_WINCH,
    MOTOR_CMD_COAST_ALL,
    MOTOR_CMD_BRAKE_ALL,
} motor_action_t;

typedef struct {
    motor_action_t action;
    int left_pct;
    int right_pct;
    int winch_pct;
    bool use_watchdog;
    const char *source;
} motor_cmd_t;

typedef enum {
    SERVO_ACTION_SET_DEG = 0,
    SERVO_ACTION_STEP_DEG,
    SERVO_ACTION_OFF,
    SERVO_ACTION_SWEEP,
} servo_action_t;

typedef struct {
    servo_action_t action;
    int value;
    const char *source;
} servo_cmd_t;

typedef struct {
    const char *name;
    gpio_num_t pin_pwm;
    gpio_num_t pin_in1;
    gpio_num_t pin_in2;
    ledc_channel_t ledc_ch;
    gpio_num_t pin_encoder_signal;
    bool encoder_enabled;
    pcnt_unit_handle_t pcnt;
    volatile bool invert;
    volatile int current_pct;
    volatile int32_t pulses_per_sec;
} dc_motor_hw_t;

static dc_motor_hw_t s_motors[NUM_DC_MOTORS] = {
    [IDX_N20_L] = {
        .name          = "N20_1(Izq)",
        .pin_pwm       = PIN_M1_PWM,
        .pin_in1       = PIN_M1_IN1,
        .pin_in2       = PIN_M1_IN2,
        .ledc_ch       = M1_LEDC_CHANNEL,
        .pin_encoder_signal = PIN_ENC_L,
        .encoder_enabled = true,
        .pcnt          = NULL,
        .invert        = M1_DEFAULT_INVERT,
        .current_pct   = 0,
        .pulses_per_sec = 0,
    },
    [IDX_N20_R] = {
        .name          = "N20_2(Der)",
        .pin_pwm       = PIN_M2_PWM,
        .pin_in1       = PIN_M2_IN1,
        .pin_in2       = PIN_M2_IN2,
        .ledc_ch       = M2_LEDC_CHANNEL,
        .pin_encoder_signal = PIN_ENC_R,
        .encoder_enabled = true,
        .pcnt          = NULL,
        .invert        = M2_DEFAULT_INVERT,
        .current_pct   = 0,
        .pulses_per_sec = 0,
    },
    [IDX_JGA25] = {
        .name          = "JGA25(Winch)",
        .pin_pwm       = PIN_M3_PWM,
        .pin_in1       = PIN_M3_IN1,
        .pin_in2       = PIN_M3_IN2,
        .ledc_ch       = M3_LEDC_CHANNEL,
        .encoder_enabled = false,
        .pcnt          = NULL,
        .invert        = M3_DEFAULT_INVERT,
        .current_pct   = 0,
        .pulses_per_sec = 0,
    },
};

static volatile int s_servo_deg = SERVO_INIT_DEG; // 0..180, o SERVO_OFF_CODE (999) si PWM libre
static QueueHandle_t s_motor_cmd_q = NULL;
static QueueHandle_t s_servo_cmd_q = NULL;
static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_adxl_dev = NULL;
static i2c_master_dev_handle_t s_itg_dev = NULL;
static i2c_master_dev_handle_t s_mag_dev = NULL;
static bool s_adxl_ok = false;
static bool s_itg_ok = false;
static bool s_mag_ok = false;
static bool s_mag_is_qmc = false;
static bool s_sensor_init_done = false;
static bool s_i2c_fault_pending = false;
static vl53l0x_t s_tof_izq = {0};
static vl53l0x_t s_tof_der = {0};

static int clamp_pct(int val)
{
    if (val > 100) return 100;
    if (val < -100) return -100;
    return val;
}

static int clamp_deg(int deg)
{
    if (deg < SERVO_MIN_DEG) return SERVO_MIN_DEG;
    if (deg > SERVO_MAX_DEG) return SERVO_MAX_DEG;
    return deg;
}

static void encoder_unit_init(dc_motor_hw_t *m)
{
    if (!m->encoder_enabled) {
        return;
    }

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

    pcnt_chan_config_t chan_cfg = {
        .edge_gpio_num  = m->pin_encoder_signal,
        .level_gpio_num = -1,
    };
    pcnt_channel_handle_t chan = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(m->pcnt, &chan_cfg, &chan));

    // Un canal ITR9608: un flanco ascendente por hueco del disco (20 por vuelta).
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan,
                                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                 PCNT_CHANNEL_EDGE_ACTION_HOLD));

    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(m->pcnt, PCNT_HIGH_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(m->pcnt, PCNT_LOW_LIMIT));

    ESP_ERROR_CHECK(pcnt_unit_enable(m->pcnt));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(m->pcnt));
    ESP_ERROR_CHECK(pcnt_unit_start(m->pcnt));
}

static int32_t encoder_get_pulses(int idx)
{
    if (idx < 0 || idx >= NUM_DC_MOTORS || s_motors[idx].pcnt == NULL) {
        return 0;
    }
    int count = 0;
    pcnt_unit_get_count(s_motors[idx].pcnt, &count);
    return (int32_t)count;
}

static void encoders_reset(void)
{
    for (int i = 0; i < NUM_DC_MOTORS; i++) {
        if (s_motors[i].pcnt != NULL) {
            pcnt_unit_clear_count(s_motors[i].pcnt);
        }
    }
    uros_logf(TAG, "Contadores ITR9608 (GPIO%d/GPIO%d) puestos a 0", PIN_ENC_L, PIN_ENC_R);
}

static void servo_hw_apply_deg(int deg)
{
    deg = clamp_deg(deg);
    uint32_t pulse_us = SERVO_MIN_US +
                        ((uint32_t)deg * (SERVO_MAX_US - SERVO_MIN_US)) / 180U;
    uint32_t max_duty = (1U << SERVO_LEDC_BITS) - 1U;
    uint32_t duty     = (pulse_us * max_duty) / SERVO_PERIOD_US;

    ESP_ERROR_CHECK(ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL));
    s_servo_deg = deg;
}

static void servo_hw_off(void)
{
    ESP_ERROR_CHECK(ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, 0));
    ESP_ERROR_CHECK(ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL));
    s_servo_deg = SERVO_OFF_CODE;
}

static void motors_and_servo_hw_init(void)
{
    // 1. Pines de direccion IN1/IN2 de los 3 motores DC (TB6612FNG_1 y TB6612FNG_2)
    uint64_t dir_mask = (1ULL << PIN_M1_IN1) | (1ULL << PIN_M1_IN2) |
                        (1ULL << PIN_M2_IN1) | (1ULL << PIN_M2_IN2) |
                        (1ULL << PIN_M3_IN1) | (1ULL << PIN_M3_IN2);

    gpio_config_t dir_cfg = {
        .pin_bit_mask = dir_mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&dir_cfg));

    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << PIN_LED_MARCHA) | (1ULL << PIN_LED_POWER),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    ESP_ERROR_CHECK(gpio_set_level(PIN_LED_MARCHA, 0));
    // LED de encendido: queda activo desde que arranca la aplicación.
    ESP_ERROR_CHECK(gpio_set_level(PIN_LED_POWER, 1));

    for (int i = 0; i < NUM_DC_MOTORS; i++) {
        gpio_set_level(s_motors[i].pin_in1, 0);
        gpio_set_level(s_motors[i].pin_in2, 0);
    }

    // 2. Timer 0 LEDC para los 3 motores; PCNT cuenta el ITR9608 de la rueda derecha.
    ledc_timer_config_t dc_timer_cfg = {
        .speed_mode      = MOTOR_LEDC_MODE,
        .duty_resolution = MOTOR_LEDC_BITS,
        .timer_num       = MOTOR_LEDC_TIMER,
        .freq_hz         = MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&dc_timer_cfg));

    for (int i = 0; i < NUM_DC_MOTORS; i++) {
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

    // 3. Timer 1 LEDC independiente (50 Hz, 14 bits) para el Micro Servo SG90 en D13
    ledc_timer_config_t servo_timer_cfg = {
        .speed_mode      = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_LEDC_BITS,
        .timer_num       = SERVO_LEDC_TIMER,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_timer_cfg));

    ledc_channel_config_t servo_ch_cfg = {
        .gpio_num   = PIN_SERVO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&servo_ch_cfg));
    // No mover el SG90 durante el arranque: el pico de corriente puede hundir
    // la alimentación y dejar el I2C bloqueado. El primer comando lo activa.
    servo_hw_off();
}

static void motor_apply_single_pwm(dc_motor_hw_t *m, int pct)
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

static void motor_apply_single_brake(dc_motor_hw_t *m)
{
    m->current_pct = 0;
    gpio_set_level(m->pin_in1, 1);
    gpio_set_level(m->pin_in2, 1);
    ledc_set_duty(MOTOR_LEDC_MODE, m->ledc_ch, 0);
    ledc_update_duty(MOTOR_LEDC_MODE, m->ledc_ch);
}

static const char *describe_motion(int l_pct, int r_pct, int w_pct)
{
    if (l_pct == 0 && r_pct == 0 && w_pct == 0) return "PARADO";
    if (l_pct == 0 && r_pct == 0) {
        return (w_pct > 0) ? "WINCH RECOGER (+)" : "WINCH SOLTAR (-)";
    }
    if (l_pct > 0 && r_pct > 0 && l_pct == r_pct) return "ADELANTE";
    if (l_pct < 0 && r_pct < 0 && l_pct == r_pct) return "ATRAS";
    if (l_pct < 0 && r_pct > 0) return "ROTAR IZQUIERDA";
    if (l_pct > 0 && r_pct < 0) return "ROTAR DERECHA";
    return "MIXTO";
}

static void enqueue_motor_cmd(motor_action_t action, int left_pct, int right_pct, int winch_pct,
                              bool use_watchdog, const char *source)
{
    if (s_motor_cmd_q == NULL) {
        return;
    }
    motor_cmd_t cmd = {
        .action       = action,
        .left_pct     = clamp_pct(left_pct),
        .right_pct    = clamp_pct(right_pct),
        .winch_pct    = clamp_pct(winch_pct),
        .use_watchdog = use_watchdog,
        .source       = source,
    };
    xQueueOverwrite(s_motor_cmd_q, &cmd);
}

static void enqueue_servo_cmd(servo_action_t action, int value, const char *source)
{
    if (s_servo_cmd_q == NULL) {
        return;
    }
    servo_cmd_t cmd = {
        .action = action,
        .value  = value,
        .source = source,
    };
    xQueueOverwrite(s_servo_cmd_q, &cmd);
}

// Tarea FreeRTOS dedicada al Micro Servo SG90 (permite angulos directos y barrido sin bloquear)
static void servo_ctrl_task(void *arg)
{
    (void)arg;
    while (1) {
        servo_cmd_t cmd;
        if (xQueueReceive(s_servo_cmd_q, &cmd, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (cmd.action == SERVO_ACTION_SET_DEG) {
            int target = clamp_deg(cmd.value);
            servo_hw_apply_deg(target);
            uros_logf(TAG, "[%s] SG90 -> %d deg", cmd.source, target);
        } else if (cmd.action == SERVO_ACTION_STEP_DEG) {
            int base = (s_servo_deg == SERVO_OFF_CODE) ? SERVO_INIT_DEG : s_servo_deg;
            int target = clamp_deg(base + cmd.value);
            servo_hw_apply_deg(target);
            uros_logf(TAG, "[%s] SG90 -> %d deg", cmd.source, target);
        } else if (cmd.action == SERVO_ACTION_OFF) {
            servo_hw_off();
            uros_logf(TAG, "[%s] SG90 -> PWM LIBRE (off)", cmd.source);
        } else if (cmd.action == SERVO_ACTION_SWEEP) {
            static const int sweep_pts[] = {0, 90, 180, 90};
            uros_logf(TAG, "[%s] SG90 barrido 0 -> 90 -> 180 -> 90...", cmd.source);
            for (size_t i = 0; i < sizeof(sweep_pts) / sizeof(sweep_pts[0]); i++) {
                servo_hw_apply_deg(sweep_pts[i]);
                // Si llega otro comando de servo a mitad del barrido, atenderlo de inmediato
                if (uxQueueMessagesWaiting(s_servo_cmd_q) > 0) {
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(550));
            }
        }
    }
}

// Tarea FreeRTOS dedicada al control de los 3 motores DC + watchdog de seguridad
static void motor_ctrl_task(void *arg)
{
    (void)arg;
    int cur_l = 0;
    int cur_r = 0;
    int cur_w = 0;
    bool prev_braked = false;
    bool watchdog_active = false;
    int64_t last_cmd_us = 0;

    while (1) {
        motor_cmd_t cmd;
        if (xQueueReceive(s_motor_cmd_q, &cmd, pdMS_TO_TICKS(50)) == pdTRUE) {
            last_cmd_us = esp_timer_get_time();

            if (cmd.action == MOTOR_CMD_BRAKE_ALL) {
                watchdog_active = false;
                for (int i = 0; i < NUM_DC_MOTORS; i++) {
                    motor_apply_single_brake(&s_motors[i]);
                }
                if (!prev_braked || cur_l != 0 || cur_r != 0 || cur_w != 0) {
                    uros_logf(TAG, "[%s] FRENO ACTIVO (3 motores DC) | Enc1=%ld Enc2=%ld EncW=%ld",
                              cmd.source,
                              (long)encoder_get_pulses(IDX_N20_L),
                              (long)encoder_get_pulses(IDX_N20_R),
                              (long)encoder_get_pulses(IDX_JGA25));
                }
                cur_l = cur_r = cur_w = 0;
                prev_braked = true;
                continue;
            }

            if (cmd.action == MOTOR_CMD_COAST_ALL) {
                watchdog_active = false;
                for (int i = 0; i < NUM_DC_MOTORS; i++) {
                    motor_apply_single_pwm(&s_motors[i], 0);
                }
                if (prev_braked || cur_l != 0 || cur_r != 0 || cur_w != 0) {
                    uros_logf(TAG, "[%s] PARADO (coast) | Enc1=%ld Enc2=%ld EncW=%ld",
                              cmd.source,
                              (long)encoder_get_pulses(IDX_N20_L),
                              (long)encoder_get_pulses(IDX_N20_R),
                              (long)encoder_get_pulses(IDX_JGA25));
                }
                cur_l = cur_r = cur_w = 0;
                prev_braked = false;
                continue;
            }

            if (cmd.action == MOTOR_CMD_BRAKE_WINCH) {
                motor_apply_single_brake(&s_motors[IDX_JGA25]);
                cur_w = 0;
                if (cur_l == 0 && cur_r == 0) {
                    watchdog_active = false;
                }
                uros_logf(TAG, "[%s] FRENO WINCH JGA25 | EncW=%ld",
                          cmd.source, (long)encoder_get_pulses(IDX_JGA25));
                continue;
            }

            int next_l = cur_l;
            int next_r = cur_r;
            int next_w = cur_w;

            if (cmd.action == MOTOR_CMD_DRIVE_ALL) {
                next_l = cmd.left_pct;
                next_r = cmd.right_pct;
                next_w = cmd.winch_pct;
            } else if (cmd.action == MOTOR_CMD_DRIVE_N20) {
                next_l = cmd.left_pct;
                next_r = cmd.right_pct;
            } else if (cmd.action == MOTOR_CMD_DRIVE_WINCH) {
                next_w = cmd.winch_pct;
            }

            motor_apply_single_pwm(&s_motors[IDX_N20_L], next_l);
            motor_apply_single_pwm(&s_motors[IDX_N20_R], next_r);
            motor_apply_single_pwm(&s_motors[IDX_JGA25], next_w);

            bool any_moving = (next_l != 0 || next_r != 0 || next_w != 0);
            watchdog_active = any_moving ? cmd.use_watchdog : false;

            if (next_l != cur_l || next_r != cur_r || next_w != cur_w || prev_braked) {
                if (!any_moving) {
                    uros_logf(TAG, "[%s] PARADO (coast) | Enc1=%ld Enc2=%ld EncW=%ld",
                              cmd.source,
                              (long)encoder_get_pulses(IDX_N20_L),
                              (long)encoder_get_pulses(IDX_N20_R),
                              (long)encoder_get_pulses(IDX_JGA25));
                } else {
                    uros_logf(TAG, "[%s] %s -> Izq=%+d%% Der=%+d%% Winch=%+d%% | SG90=%d",
                              cmd.source,
                              describe_motion(next_l, next_r, next_w),
                              next_l, next_r, next_w,
                              s_servo_deg);
                }
            }

            cur_l = next_l;
            cur_r = next_r;
            cur_w = next_w;
            prev_braked = false;
        }

        if (watchdog_active) {
            int64_t elapsed_ms = (esp_timer_get_time() - last_cmd_us) / 1000;
            if (elapsed_ms > MOTOR_WATCHDOG_MS) {
                watchdog_active = false;
                for (int i = 0; i < NUM_DC_MOTORS; i++) {
                    motor_apply_single_pwm(&s_motors[i], 0);
                }
                cur_l = cur_r = cur_w = 0;
                prev_braked = false;
                uros_logf(TAG, "[WATCHDOG] Sin /cmd_vel en %lld ms -> Motores DC PARADOS",
                          (long long)elapsed_ms);
            }
        }
    }
}

// Callback micro-ROS para /cmd_vel (geometry_msgs/msg/Twist):
//   linear.x  : Avance (+) / Retroceso (-) de los 2 N20
//   angular.z : Rotar Izq (+) / Rotar Der (-) de los 2 N20
//   linear.z  : Recoger (+) / Soltar (-) motor JGA25-370 (Winch)
static void on_uros_twist3(float linear_x, float angular_z, float linear_z)
{
    float scale_n20 = (fabsf(linear_x) > 1.5f || fabsf(angular_z) > 1.5f) ? 1.0f : 100.0f;
    float lin_pct = linear_x * scale_n20;
    float ang_pct = angular_z * scale_n20;

    float left_f  = lin_pct - ang_pct;
    float right_f = lin_pct + ang_pct;

    float max_abs = fmaxf(fabsf(left_f), fabsf(right_f));
    if (max_abs > 100.0f) {
        left_f  = (left_f * 100.0f) / max_abs;
        right_f = (right_f * 100.0f) / max_abs;
    }

    float scale_w = (fabsf(linear_z) > 1.5f) ? 1.0f : 100.0f;
    float winch_f = linear_z * scale_w;

    int left_pct  = clamp_pct((int)lroundf(left_f));
    int right_pct = clamp_pct((int)lroundf(right_f));
    int winch_pct = clamp_pct((int)lroundf(winch_f));

    if (abs(left_pct) < 3) left_pct = 0;
    if (abs(right_pct) < 3) right_pct = 0;
    if (abs(winch_pct) < 3) winch_pct = 0;

    enqueue_motor_cmd(MOTOR_CMD_DRIVE_ALL, left_pct, right_pct, winch_pct, true, "uROS");
}

// Callback micro-ROS para comandos auxiliares en /prueba/cmd (std_msgs/msg/String)
static void on_uros_cmd(const char *raw_cmd)
{
    while (*raw_cmd && isspace((unsigned char)*raw_cmd)) raw_cmd++;

    if (strcmp(raw_cmd, "stop") == 0 || strcmp(raw_cmd, "s") == 0) {
        enqueue_motor_cmd(MOTOR_CMD_COAST_ALL, 0, 0, 0, false, "uROS");
    } else if (strcmp(raw_cmd, "brake") == 0 || strcmp(raw_cmd, "b") == 0) {
        enqueue_motor_cmd(MOTOR_CMD_BRAKE_ALL, 0, 0, 0, false, "uROS");
    } else if (strcmp(raw_cmd, "wstop") == 0) {
        enqueue_motor_cmd(MOTOR_CMD_DRIVE_WINCH, 0, 0, 0, false, "uROS");
    } else if (strcmp(raw_cmd, "wbrake") == 0) {
        enqueue_motor_cmd(MOTOR_CMD_BRAKE_WINCH, 0, 0, 0, false, "uROS");
    } else if (strncmp(raw_cmd, "winch ", 6) == 0) {
        int w = 0;
        if (sscanf(raw_cmd + 6, "%d", &w) == 1) {
            enqueue_motor_cmd(MOTOR_CMD_DRIVE_WINCH, 0, 0, w, false, "uROS");
        }
    } else if (strncmp(raw_cmd, "servo ", 6) == 0) {
        const char *arg = raw_cmd + 6;
        while (*arg && isspace((unsigned char)*arg)) arg++;
        if (strcmp(arg, "off") == 0) {
            enqueue_servo_cmd(SERVO_ACTION_OFF, 0, "uROS");
        } else if (strcmp(arg, "sweep") == 0) {
            enqueue_servo_cmd(SERVO_ACTION_SWEEP, 0, "uROS");
        } else if (arg[0] == '+' || arg[0] == '-') {
            int delta = atoi(arg);
            enqueue_servo_cmd(SERVO_ACTION_STEP_DEG, delta, "uROS");
        } else {
            int deg = 0;
            if (sscanf(arg, "%d", &deg) == 1) {
                enqueue_servo_cmd(SERVO_ACTION_SET_DEG, deg, "uROS");
            }
        }
    } else if (strcmp(raw_cmd, "sweep") == 0) {
        enqueue_servo_cmd(SERVO_ACTION_SWEEP, 0, "uROS");
    } else if (strcmp(raw_cmd, "zero") == 0 || strcmp(raw_cmd, "z") == 0) {
        encoders_reset();
    } else if (strcmp(raw_cmd, "inv1") == 0) {
        s_motors[IDX_N20_L].invert = !s_motors[IDX_N20_L].invert;
        uros_logf(TAG, "Inversion Motor 1 (%s) = %s",
                  s_motors[IDX_N20_L].name, s_motors[IDX_N20_L].invert ? "SI" : "NO");
    } else if (strcmp(raw_cmd, "inv2") == 0) {
        s_motors[IDX_N20_R].invert = !s_motors[IDX_N20_R].invert;
        uros_logf(TAG, "Inversion Motor 2 (%s) = %s",
                  s_motors[IDX_N20_R].name, s_motors[IDX_N20_R].invert ? "SI" : "NO");
    } else if (strcmp(raw_cmd, "inv3") == 0) {
        s_motors[IDX_JGA25].invert = !s_motors[IDX_JGA25].invert;
        uros_logf(TAG, "Inversion Motor 3 (%s) = %s",
                  s_motors[IDX_JGA25].name, s_motors[IDX_JGA25].invert ? "SI" : "NO");
    } else if (strncmp(raw_cmd, "tank ", 5) == 0) {
        int l = 0, r = 0, w = 0;
        int n = sscanf(raw_cmd + 5, "%d %d %d", &l, &r, &w);
        if (n == 3) {
            enqueue_motor_cmd(MOTOR_CMD_DRIVE_ALL, l, r, w, true, "uROS");
        } else if (n == 2) {
            enqueue_motor_cmd(MOTOR_CMD_DRIVE_N20, l, r, 0, true, "uROS");
        }
    } else {
        uros_logf(TAG, "Comando desconocido en /prueba/cmd: '%s'", raw_cmd);
    }
}

static void on_uros_conn_change(bool connected)
{
    if (!connected) {
        enqueue_motor_cmd(MOTOR_CMD_COAST_ALL, 0, 0, 0, false, "uROS-lost");
    }
}

static esp_err_t sensor_i2c_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    esp_err_t err = i2c_master_transmit(dev, data, sizeof(data), SENSOR_I2C_TIMEOUT);
    if (err == ESP_ERR_INVALID_STATE) s_i2c_fault_pending = true;
    return err;
}

static esp_err_t sensor_i2c_read(i2c_master_dev_handle_t dev, uint8_t reg,
                                 uint8_t *data, size_t len)
{
    esp_err_t err = i2c_master_transmit_receive(dev, &reg, 1, data, len,
                                                SENSOR_I2C_TIMEOUT);
    if (err == ESP_ERR_INVALID_STATE) s_i2c_fault_pending = true;
    return err;
}

static esp_err_t sensor_i2c_add_device(uint8_t address, i2c_master_dev_handle_t *dev)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = SENSOR_I2C_HZ,
    };
    return i2c_master_bus_add_device(s_i2c_bus, &cfg, dev);
}

static bool adxl345_init(void)
{
    uint8_t address;
    if (i2c_master_probe(s_i2c_bus, ADXL345_ADDR_1, SENSOR_I2C_TIMEOUT) == ESP_OK) {
        address = ADXL345_ADDR_1;
    } else if (i2c_master_probe(s_i2c_bus, ADXL345_ADDR_2, SENSOR_I2C_TIMEOUT) == ESP_OK) {
        address = ADXL345_ADDR_2;
    } else {
        ESP_LOGW(TAG, "ADXL345 de la GY-85 no detectado (0x53/0x1D)");
        return false;
    }
    if (sensor_i2c_add_device(address, &s_adxl_dev) != ESP_OK) return false;

    // 100 Hz, rango ±2 g en modo full-resolution y medida activa.
    if (sensor_i2c_write(s_adxl_dev, 0x2C, 0x0A) != ESP_OK ||
        sensor_i2c_write(s_adxl_dev, 0x31, 0x08) != ESP_OK ||
        sensor_i2c_write(s_adxl_dev, 0x2D, 0x08) != ESP_OK) {
        ESP_LOGW(TAG, "No se pudo configurar el ADXL345");
        return false;
    }
    uros_logf(TAG, "ADXL345 de GY-85 listo en 0x%02X", address);
    return true;
}

static bool itg3205_init(void)
{
    uint8_t address;
    if (i2c_master_probe(s_i2c_bus, ITG3205_ADDR_1, SENSOR_I2C_TIMEOUT) == ESP_OK) {
        address = ITG3205_ADDR_1;
    } else if (i2c_master_probe(s_i2c_bus, ITG3205_ADDR_2, SENSOR_I2C_TIMEOUT) == ESP_OK) {
        address = ITG3205_ADDR_2;
    } else {
        ESP_LOGW(TAG, "ITG-3205 de GY-85 no detectado (0x68/0x69)");
        return false;
    }
    if (sensor_i2c_add_device(address, &s_itg_dev) != ESP_OK) return false;

    // Despertar el giroscopio: 100 Hz, ±2000 °/s y filtro digital de 42 Hz.
    if (sensor_i2c_write(s_itg_dev, 0x3E, 0x00) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(50));
    if (sensor_i2c_write(s_itg_dev, 0x15, 9) != ESP_OK ||
        sensor_i2c_write(s_itg_dev, 0x16, 0x1B) != ESP_OK) return false;
    uros_logf(TAG, "ITG-3205 de GY-85 listo en 0x%02X", address);
    return true;
}

static bool gy85_magnetometer_init(void)
{
    if (i2c_master_probe(s_i2c_bus, HMC5883_ADDR, SENSOR_I2C_TIMEOUT) == ESP_OK) {
        if (sensor_i2c_add_device(HMC5883_ADDR, &s_mag_dev) != ESP_OK) return false;
        if (sensor_i2c_write(s_mag_dev, 0x00, 0x70) != ESP_OK ||
            sensor_i2c_write(s_mag_dev, 0x01, 0x20) != ESP_OK ||
            sensor_i2c_write(s_mag_dev, 0x02, 0x00) != ESP_OK) return false;
        s_mag_is_qmc = false;
        uros_logf(TAG, "Magnetometro HMC5883L de GY-85 listo");
        return true;
    }
    if (i2c_master_probe(s_i2c_bus, QMC5883_ADDR, SENSOR_I2C_TIMEOUT) == ESP_OK) {
        if (sensor_i2c_add_device(QMC5883_ADDR, &s_mag_dev) != ESP_OK) return false;
        if (sensor_i2c_write(s_mag_dev, 0x0B, 0x01) != ESP_OK ||
            sensor_i2c_write(s_mag_dev, 0x09, 0x05) != ESP_OK) return false;
        s_mag_is_qmc = true;
        uros_logf(TAG, "Magnetometro QMC5883L de GY-85 listo");
        return true;
    }
    ESP_LOGW(TAG, "Magnetometro de GY-85 no detectado (0x1E/0x0D)");
    return false;
}

static void gy85_init(void)
{
    s_adxl_ok = adxl345_init();
    s_itg_ok = itg3205_init();
    s_mag_ok = gy85_magnetometer_init();
    if (!s_adxl_ok && !s_itg_ok && !s_mag_ok) {
        ESP_LOGW(TAG, "No se detecto ningun chip de la GY-85 en el bus I2C");
    }
}

static bool tof_init_one(vl53l0x_t *sensor, gpio_num_t xshut, uint8_t new_addr,
                         const char *name)
{
    gpio_set_level(xshut, 1);
    // Igualar el arranque a la prueba individual (20 ms tras liberar XSHUT).
    vTaskDelay(pdMS_TO_TICKS(20));
    esp_err_t err = vl53l0x_init(sensor, s_i2c_bus, VL53L0X_DEFAULT_ADDR,
                                 SENSOR_I2C_HZ);
    if (err == ESP_OK) {
        err = vl53l0x_configure_long_range(sensor);
    }
    if (err == ESP_OK) {
        err = vl53l0x_set_address(sensor, new_addr);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s no inicializado: %s", name, esp_err_to_name(err));
        return false;
    }
    uros_logf(TAG, "%s listo en 0x%02X", name, new_addr);
    return true;
}

static void tof_init_all(void)
{
    gpio_config_t xshut_cfg = {
        .pin_bit_mask = (1ULL << PIN_TOF_IZQ_XSHUT) | (1ULL << PIN_TOF_DER_XSHUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&xshut_cfg));

    // Apagar los dos para que ninguno responda en la dirección por defecto 0x29.
    gpio_set_level(PIN_TOF_IZQ_XSHUT, 0);
    gpio_set_level(PIN_TOF_DER_XSHUT, 0);
    vTaskDelay(pdMS_TO_TICKS(20));

    memset(&s_tof_izq, 0, sizeof(s_tof_izq));
    memset(&s_tof_der, 0, sizeof(s_tof_der));
    bool izq_ok = tof_init_one(&s_tof_izq, PIN_TOF_IZQ_XSHUT, TOF_IZQ_ADDR,
                               "ToF izquierdo");
    // Si el izquierdo no pudo cambiar de 0x29, mantenerlo apagado al despertar
    // el derecho para evitar que ambos respondan a la misma dirección.
    if (!izq_ok) gpio_set_level(PIN_TOF_IZQ_XSHUT, 0);
    bool der_ok = tof_init_one(&s_tof_der, PIN_TOF_DER_XSHUT, TOF_DER_ADDR,
                               "ToF derecho");
    if (!der_ok) gpio_set_level(PIN_TOF_DER_XSHUT, 0);
}

static int tof_read_mm(vl53l0x_t *sensor)
{
    if (!sensor->initialized) return -1;
    vl53l0x_measurement_t measurement;
    esp_err_t err = vl53l0x_read_single(sensor, &measurement);
    if (err != ESP_OK) {
        if (err == ESP_ERR_INVALID_STATE) s_i2c_fault_pending = true;
        static bool logged_left_error = false;
        static bool logged_right_error = false;
        bool *logged = (sensor->address == TOF_IZQ_ADDR) ?
                       &logged_left_error : &logged_right_error;
        if (!*logged) {
            ESP_LOGW(TAG, "Primera lectura ToF 0x%02X fallo: %s",
                     sensor->address, esp_err_to_name(err));
            *logged = true;
        }
        return -1;
    }
    if (!measurement.valid || measurement.distance_mm >= 8190) {
        return -1;
    }
    return (int)measurement.distance_mm;
}

static void sensor_i2c_recover_if_needed(void)
{
    if (!s_i2c_fault_pending) return;
    s_i2c_fault_pending = false;

    esp_err_t err = i2c_master_bus_reset(s_i2c_bus);
    if (err == ESP_OK) {
        ESP_LOGW(TAG, "Controlador I2C reiniciado tras ESP_ERR_INVALID_STATE; reintento en siguiente ciclo");
    } else {
        s_i2c_fault_pending = true;
        ESP_LOGE(TAG, "No se pudo recuperar el bus I2C: %s", esp_err_to_name(err));
    }
}

static bool adxl345_read(float *ax, float *ay, float *az)
{
    if (!s_adxl_ok) return false;
    uint8_t raw[6];
    esp_err_t err = sensor_i2c_read(s_adxl_dev, 0x32, raw, sizeof(raw));
    if (err != ESP_OK) {
        static bool logged_error = false;
        if (!logged_error) {
            ESP_LOGW(TAG, "Primera lectura ADXL345 fallo: %s", esp_err_to_name(err));
            logged_error = true;
        }
        return false;
    }
    int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
    int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
    int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);
    *ax = (float)rx / 256.0f;
    *ay = (float)ry / 256.0f;
    *az = (float)rz / 256.0f;
    return true;
}

static bool itg3205_read(float *gx, float *gy, float *gz, float *temp_c)
{
    if (!s_itg_ok) return false;
    uint8_t raw[8];
    esp_err_t err = sensor_i2c_read(s_itg_dev, 0x1B, raw, sizeof(raw));
    if (err != ESP_OK) {
        static bool logged_error = false;
        if (!logged_error) {
            ESP_LOGW(TAG, "Primera lectura ITG-3205 fallo: %s", esp_err_to_name(err));
            logged_error = true;
        }
        return false;
    }
    int16_t rt = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t rx = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t ry = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t rz = (int16_t)((raw[6] << 8) | raw[7]);
    *temp_c = 35.0f + (((float)rt + 13200.0f) / 280.0f);
    *gx = (float)rx / 14.375f;
    *gy = (float)ry / 14.375f;
    *gz = (float)rz / 14.375f;
    return true;
}

static bool gy85_magnetometer_read(float *mx, float *my, float *mz)
{
    if (!s_mag_ok) return false;
    uint8_t raw[6];
    if (s_mag_is_qmc) {
        if (sensor_i2c_read(s_mag_dev, 0x00, raw, sizeof(raw)) != ESP_OK) return false;
        int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
        int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
        int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);
        *mx = (float)rx / 120.0f;
        *my = (float)ry / 120.0f;
        *mz = (float)rz / 120.0f;
    } else {
        if (sensor_i2c_read(s_mag_dev, 0x03, raw, sizeof(raw)) != ESP_OK) return false;
        int16_t rx = (int16_t)((raw[0] << 8) | raw[1]);
        int16_t rz = (int16_t)((raw[2] << 8) | raw[3]);
        int16_t ry = (int16_t)((raw[4] << 8) | raw[5]);
        *mx = (float)rx / 10.9f;
        *my = (float)ry / 10.9f;
        *mz = (float)rz / 10.9f;
    }
    return true;
}

// Los datos se envían como un mensaje estructurado por el topic ya existente
// /prueba/log; así se conserva el límite de publishers de este firmware.
static void sensors_task(void *arg)
{
    (void)arg;
    while (1) {
        if (!s_sensor_init_done) {
            tof_init_all();
            gy85_init();
            s_sensor_init_done = true;
        }
        if (!s_tof_izq.initialized && !s_tof_der.initialized &&
            !s_adxl_ok && !s_itg_ok && !s_mag_ok) {
            uros_logf(TAG, "No se detectan sensores I2C; reintentando");
            esp_err_t reset_err = i2c_master_bus_reset(s_i2c_bus);
            if (reset_err != ESP_OK) {
                ESP_LOGE(TAG, "Reset I2C antes de reintentar fallo: %s",
                         esp_err_to_name(reset_err));
            }
            s_sensor_init_done = false;
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        while (1) {
            int tof_izq_mm = tof_read_mm(&s_tof_izq);
            int tof_der_mm = tof_read_mm(&s_tof_der);
            float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, temp_c = 0;
            float mx = 0, my = 0, mz = 0;
            bool acc_ok = adxl345_read(&ax, &ay, &az);
            bool gyro_ok = itg3205_read(&gx, &gy, &gz, &temp_c);
            bool mag_ok = gy85_magnetometer_read(&mx, &my, &mz);
            sensor_i2c_recover_if_needed();
            char telemetry[UROS_LOG_MAX_LEN];
            snprintf(telemetry, sizeof(telemetry),
                     "SENSORES|tof_izq_mm=%d|tof_der_mm=%d|imu=%d|ax=%.3f|ay=%.3f|az=%.3f|gx=%.2f|gy=%.2f|gz=%.2f|temp_c=%.2f|mag=%d|mx=%.1f|my=%.1f|mz=%.1f",
                     tof_izq_mm, tof_der_mm, (acc_ok && gyro_ok) ? 1 : 0,
                     ax, ay, az, gx, gy, gz, temp_c,
                     mag_ok ? 1 : 0, mx, my, mz);
            uros_logf(TAG, "%s", telemetry);
            vTaskDelay(pdMS_TO_TICKS(250));
        }
    }
}

// Segundo publisher micro-ROS: /motores/telemetria (geometry_msgs/msg/Twist)
//   linear.x  = pulsos ITR9608 N20_1 (Izq, GPIO34)
//   linear.y  = pulsos ITR9608 N20_2 (Der, GPIO36/VP)
//   linear.z  = 0 (JGA25-370 sin encoder)
//   angular.x = PWM% N20_1 (Izq)
//   angular.y = PWM% N20_2 (Der)
//   angular.z = servo_deg * 1000 + (PWM% JGA25-370 + 500)
//               (decodificacion exacta: servo = raw // 1000, pwm_jga25 = (raw % 1000) - 500)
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
    int servo_code = s_servo_deg;
    int winch_pct  = clamp_pct(s_motors[IDX_JGA25].current_pct);

    msg.linear.x  = (double)encoder_get_pulses(IDX_N20_L);
    msg.linear.y  = (double)encoder_get_pulses(IDX_N20_R);
    msg.linear.z  = (double)encoder_get_pulses(IDX_JGA25);
    msg.angular.x = (double)s_motors[IDX_N20_L].current_pct;
    msg.angular.y = (double)s_motors[IDX_N20_R].current_pct;
    msg.angular.z = (double)(servo_code * 1000 + (winch_pct + 500));
    return rcl_publish(pub, &msg, NULL);
}

// Tarea FreeRTOS de monitorizacion de pulsos ITR9608
static void encoder_monitor_task(void *arg)
{
    (void)arg;
    int32_t prev_pulses[NUM_DC_MOTORS] = {0, 0, 0};
    int sample_div = 0;
    int log_div = 0;
    int left_level = gpio_get_level(PIN_ENC_L);
    int right_level = gpio_get_level(PIN_ENC_R);
    uint32_t left_raw_edges = 0;
    uint32_t right_raw_edges = 0;

    while (1) {
        // Muestrear rapido los GPIO de encoder mientras PCNT cuenta por hardware.
        // Esto permite distinguir una señal que no cambia de un fallo de PCNT.
        vTaskDelay(pdMS_TO_TICKS(1));
        int next_left_level = gpio_get_level(PIN_ENC_L);
        if (next_left_level != left_level) {
            left_raw_edges++;
            left_level = next_left_level;
        }
        int next_right_level = gpio_get_level(PIN_ENC_R);
        if (next_right_level != right_level) {
            right_raw_edges++;
            right_level = next_right_level;
        }

        sample_div++;
        if (sample_div < 250) {
            continue;
        }
        sample_div = 0;

        int32_t now_pulses[NUM_DC_MOTORS];
        for (int i = 0; i < NUM_DC_MOTORS; i++) {
            now_pulses[i] = encoder_get_pulses(i);
            int32_t d = now_pulses[i] - prev_pulses[i];
            prev_pulses[i] = now_pulses[i];
            s_motors[i].pulses_per_sec = d * 4;
        }

        log_div++;
        if (log_div >= 4) { // diagnóstico una vez por segundo
            log_div = 0;
            if (s_motors[IDX_N20_L].current_pct != 0 ||
                s_motors[IDX_N20_R].current_pct != 0 ||
                left_raw_edges != 0 || right_raw_edges != 0) {
                uros_logf(TAG,
                          "[ENC_DIAG] L(GPIO%d)=%d fl=%lu PCNT=%ld | R(GPIO%d)=%d fl=%lu PCNT=%ld",
                          PIN_ENC_L, left_level, (unsigned long)left_raw_edges,
                          (long)now_pulses[IDX_N20_L],
                          PIN_ENC_R, right_level, (unsigned long)right_raw_edges,
                          (long)now_pulses[IDX_N20_R]);
            }
            left_raw_edges = 0;
            right_raw_edges = 0;
        }
    }
}

// LED de marcha: fijo al avanzar/retroceder y parpadeando cuando las órdenes
// de las dos ruedas difieren (giro o trayectoria curva). Se apaga en reposo.
static void motion_led_task(void *arg)
{
    (void)arg;
    bool led_on = false;

    while (1) {
        int left_pct = s_motors[IDX_N20_L].current_pct;
        int right_pct = s_motors[IDX_N20_R].current_pct;
        bool moving = (left_pct != 0 || right_pct != 0);
        bool turning = moving && (left_pct != right_pct);

        if (!moving) {
            led_on = false;
            gpio_set_level(PIN_LED_MARCHA, 0);
            vTaskDelay(pdMS_TO_TICKS(100));
        } else if (!turning) {
            led_on = true;
            gpio_set_level(PIN_LED_MARCHA, 1);
            vTaskDelay(pdMS_TO_TICKS(100));
        } else {
            led_on = !led_on;
            gpio_set_level(PIN_LED_MARCHA, led_on ? 1 : 0);
            vTaskDelay(pdMS_TO_TICKS(250));
        }
    }
}

// Consola local opcional por USB (UART0) para probar los 4 motores sin Wi-Fi
static void console_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));

    int local_speed = 60;
    int esc_state = 0;

    ESP_LOGI(TAG, "Consola USB activa: Flechas=N20, u/j/k=JGA25(+/-/freno), ,/./c/v/n/x/o=SG90, Espacio=parar, b=freno, +/-=vel, 1/2/3=inv, z=reset enc");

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
            esc_state = (ch == '[' || ch == 'O') ? 2 : 0;
            continue;
        } else if (esc_state == 2) {
            esc_state = 0;
            if (ch == 'A') { // Flecha Arriba
                enqueue_motor_cmd(MOTOR_CMD_DRIVE_N20, local_speed, local_speed, 0, false, "USB");
            } else if (ch == 'B') { // Flecha Abajo
                enqueue_motor_cmd(MOTOR_CMD_DRIVE_N20, -local_speed, -local_speed, 0, false, "USB");
            } else if (ch == 'D') { // Flecha Izquierda
                enqueue_motor_cmd(MOTOR_CMD_DRIVE_N20, -local_speed, local_speed, 0, false, "USB");
            } else if (ch == 'C') { // Flecha Derecha
                enqueue_motor_cmd(MOTOR_CMD_DRIVE_N20, local_speed, -local_speed, 0, false, "USB");
            }
            continue;
        }

        if (ch == ' ' || ch == 's' || ch == 'S' || ch == '0') {
            enqueue_motor_cmd(MOTOR_CMD_COAST_ALL, 0, 0, 0, false, "USB");
        } else if (ch == 'b' || ch == 'B') {
            enqueue_motor_cmd(MOTOR_CMD_BRAKE_ALL, 0, 0, 0, false, "USB");
        } else if (ch == 'u' || ch == 'U') {
            enqueue_motor_cmd(MOTOR_CMD_DRIVE_WINCH, 0, 0, local_speed, false, "USB");
        } else if (ch == 'j' || ch == 'J') {
            enqueue_motor_cmd(MOTOR_CMD_DRIVE_WINCH, 0, 0, -local_speed, false, "USB");
        } else if (ch == 'k' || ch == 'K') {
            enqueue_motor_cmd(MOTOR_CMD_BRAKE_WINCH, 0, 0, 0, false, "USB");
        } else if (ch == ',' || ch == '[') {
            enqueue_servo_cmd(SERVO_ACTION_STEP_DEG, -10, "USB");
        } else if (ch == '.' || ch == ']') {
            enqueue_servo_cmd(SERVO_ACTION_STEP_DEG, +10, "USB");
        } else if (ch == '<' || ch == '{') {
            enqueue_servo_cmd(SERVO_ACTION_STEP_DEG, -5, "USB");
        } else if (ch == '>' || ch == '}') {
            enqueue_servo_cmd(SERVO_ACTION_STEP_DEG, +5, "USB");
        } else if (ch == 'v' || ch == 'V') {
            enqueue_servo_cmd(SERVO_ACTION_SET_DEG, 0, "USB");
        } else if (ch == 'c' || ch == 'C') {
            enqueue_servo_cmd(SERVO_ACTION_SET_DEG, 90, "USB");
        } else if (ch == 'n' || ch == 'N') {
            enqueue_servo_cmd(SERVO_ACTION_SET_DEG, 180, "USB");
        } else if (ch == 'x' || ch == 'X') {
            enqueue_servo_cmd(SERVO_ACTION_SWEEP, 0, "USB");
        } else if (ch == 'o' || ch == 'O') {
            enqueue_servo_cmd(SERVO_ACTION_OFF, 0, "USB");
        } else if (ch == 'z' || ch == 'Z') {
            encoders_reset();
        } else if (ch == '1') {
            on_uros_cmd("inv1");
        } else if (ch == '2') {
            on_uros_cmd("inv2");
        } else if (ch == '3') {
            on_uros_cmd("inv3");
        } else if (ch == '+' || ch == '=') {
            local_speed = clamp_pct(local_speed + 10);
            if (local_speed < 10) local_speed = 10;
            ESP_LOGI(TAG, "[USB] Velocidad DC = %d%%", local_speed);
        } else if (ch == '-') {
            local_speed = clamp_pct(local_speed - 10);
            if (local_speed < 10) local_speed = 10;
            ESP_LOGI(TAG, "[USB] Velocidad DC = %d%%", local_speed);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Control Remoto 4 Motores + 2 Drivers TB6612FNG (FreeRTOS + micro-ROS) ===");
    ESP_LOGI(TAG, "TB6612FNG_1 Canal A (N20_1 Izq) : PWMA=GPIO%d, AIN1=GPIO%d, AIN2=GPIO%d | ITR9608 OUT=GPIO%d",
             PIN_M1_PWM, PIN_M1_IN1, PIN_M1_IN2, PIN_ENC_L);
    ESP_LOGI(TAG, "TB6612FNG_1 Canal B (N20_2 Der) : PWMB=GPIO%d, BIN1=GPIO%d, BIN2=GPIO%d | ITR9608 OUT=GPIO%d",
             PIN_M2_PWM, PIN_M2_IN1, PIN_M2_IN2, PIN_ENC_R);
    ESP_LOGI(TAG, "TB6612FNG_2 Canal A (JGA25 Winch): PWMA=GPIO%d, AIN1=GPIO%d, AIN2=GPIO%d | sin encoder",
             PIN_M3_PWM, PIN_M3_IN1, PIN_M3_IN2);
    ESP_LOGI(TAG, "Micro Servo SG90                : PWM=GPIO%d (50 Hz, apagado al arrancar)",
             PIN_SERVO);
    ESP_LOGI(TAG, "LED marcha GPIO%d; LED encendido GPIO%d; ITR9608: 2 encoders (GPIO%d/GPIO%d), sin cuadratura",
             PIN_LED_MARCHA, PIN_LED_POWER, PIN_ENC_L, PIN_ENC_R);

    s_motor_cmd_q = xQueueCreate(1, sizeof(motor_cmd_t));
    s_servo_cmd_q = xQueueCreate(1, sizeof(servo_cmd_t));

    // Configurar primero GPIO, PWM y PCNT. El bus I2C se crea después para
    // que SDA/SCL queden bajo el control del driver I2C durante las lecturas.
    motors_and_servo_hw_init();
    ESP_LOGI(TAG, "Motores/servo configurados; inicializando bus I2C");

    i2c_master_bus_config_t i2c_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_LOGI(TAG, "I2C: SDA=GPIO%d, SCL=GPIO%d, %d kHz",
             PIN_I2C_SDA, PIN_I2C_SCL, SENSOR_I2C_HZ / 1000);
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_cfg, &s_i2c_bus));

    // Arrancar los sensores después de reservar/configurar los GPIO y periféricos
    // de motores/servo evita lecturas I2C mientras esas configuraciones están en curso.
    tof_init_all();
    gy85_init();
    s_sensor_init_done = true;
    // Verificar lecturas antes de iniciar Wi-Fi/micro-ROS.
    ESP_LOGI(TAG, "I2C listo; leyendo sensores 1500 ms antes de Wi-Fi");
    xTaskCreate(sensors_task, "sensors_i2c", 6144, NULL, 4, NULL);
    vTaskDelay(pdMS_TO_TICKS(1500));

    xTaskCreate(motor_ctrl_task, "motor_ctrl", 4096, NULL, 6, NULL);
    xTaskCreate(servo_ctrl_task, "servo_ctrl", 3072, NULL, 5, NULL);
    xTaskCreate(encoder_monitor_task, "enc_mon", 3072, NULL, 4, NULL);
    xTaskCreate(motion_led_task, "motion_led", 2048, NULL, 3, NULL);
    xTaskCreate(console_task, "usb_console", 4096, NULL, 4, NULL);

    uros_helper_cfg_t uros_cfg = {
        .node_name      = "esp32_motores",
        .cmd_cb         = on_uros_cmd,
        .twist_topic    = "cmd_vel",
        .twist3_cb      = on_uros_twist3,
        .conn_cb        = on_uros_conn_change,
        .pub2_init_fn   = telemetria_pub_init,
        .pub2_tick_fn   = telemetria_pub_tick,
        .pub2_period_ms = 100,
    };
    uros_helper_start(&uros_cfg);
}
