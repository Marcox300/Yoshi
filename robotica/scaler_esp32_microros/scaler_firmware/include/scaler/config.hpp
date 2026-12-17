#pragma once
// Todos los pines, constantes y umbrales del robot. Lo marcado con  // MEDIR  son estimaciones:
// se ajustan con el robot real (los valores de parada/salto vienen de Javi/sim).
#include <cstdint>
#include "driver/gpio.h"
#include "driver/ledc.h"

namespace scaler {
namespace cfg {

// ------------------------------------------------------------------ pines (tabla completa en README.md)
// En los dos drivers VCC y STBY van a 3V3 (siempre habilitados) y VM a la bateria.
// TB6612FNG_1: N20_1 izquierdo (canal A, AO1/AO2) y N20_2 derecho (canal B, BO1/BO2)
constexpr gpio_num_t N20L_PWM = GPIO_NUM_21, N20L_IN1 = GPIO_NUM_26, N20L_IN2 = GPIO_NUM_27;
constexpr gpio_num_t N20R_PWM = GPIO_NUM_18, N20R_IN1 = GPIO_NUM_19, N20R_IN2 = GPIO_NUM_23;
// TB6612FNG_2: winch JGA25-370 (canal A, AO1/AO2). Canal B sin conectar.
constexpr gpio_num_t WINCH_PWM = GPIO_NUM_4, WINCH_IN1 = GPIO_NUM_5, WINCH_IN2 = GPIO_NUM_2;
// Invierte el sentido si el motor gira al reves (duty + = manivela hacia delante / winch tensando)
constexpr bool N20L_INVERT = false, N20R_INVERT = false, WINCH_INVERT = false;

// Encoders de cuadratura (fases A y B, decodificados en x4). Con B = GPIO_NUM_NC cuenta un solo canal.
constexpr gpio_num_t ENC_L_A = GPIO_NUM_32, ENC_L_B = GPIO_NUM_33;
constexpr gpio_num_t ENC_R_A = GPIO_NUM_14, ENC_R_B = GPIO_NUM_15;
constexpr gpio_num_t ENC_W_A = GPIO_NUM_36, ENC_W_B = GPIO_NUM_39;   // winch; solo entrada, sin pull-up interno
// Con duty + el encoder debe contar hacia arriba. Al invertir un motor se invierte tambien su encoder; si aun asi
// cuenta al reves (fases A/B cruzadas), niega el valor. Con el signo mal, aparcar las patas no converge.   // MEDIR
constexpr bool ENC_L_INVERT = N20L_INVERT, ENC_R_INVERT = N20R_INVERT, ENC_W_INVERT = WINCH_INVERT;
constexpr float ENC_PULSES_PER_MOTOR_REV = 7.0f;    // pulsos de UNA fase por vuelta del motor (tipico N20) // MEDIR
constexpr float N20_GEAR_RATIO = 298.0f;            // reductora del N20                         // MEDIR
constexpr float ENC_TICKS_PER_CRANK_REV =
    ENC_PULSES_PER_MOTOR_REV * N20_GEAR_RATIO * (ENC_L_B == GPIO_NUM_NC ? 1.0f : 4.0f);
constexpr float ENC_W_TICKS_PER_REV = 1.0f;         // winch sin calibrar: solo se usan los ticks en bruto

constexpr gpio_num_t SERVO_PIN = GPIO_NUM_13;       // SG90
constexpr gpio_num_t LATCH_PIN = GPIO_NUM_34;       // KW12-3, pull-up externo 4.7k + 100 nF
constexpr bool LATCH_ACTIVE_LOW = true;             // pulsado = GND
constexpr bool LATCH_INTERNAL_PULLUP = false;       // GPIO34 no tiene pull-up interno
constexpr gpio_num_t LED_PIN = GPIO_NUM_12;
// Boton de inicio / parada: el BOOT de la placa (a GND, pull-up). GPIO23, el anterior, es ahora BIN2.
// No mantenerlo pulsado al encender: el ESP32 entraria en modo de descarga.
constexpr gpio_num_t START_PIN = GPIO_NUM_0;

// SDA pasa de GPIO21 (ahora PWMA del N20_1) a GPIO25, que queda libre: hay que mover el cable de los 2 ToF y la IMU.
constexpr gpio_num_t I2C_SDA = GPIO_NUM_25, I2C_SCL = GPIO_NUM_22;
constexpr uint32_t I2C_HZ = 100000;
constexpr gpio_num_t TOF1_XSHUT = GPIO_NUM_16, TOF2_XSHUT = GPIO_NUM_17;
constexpr uint8_t TOF1_ADDR = 0x30, TOF2_ADDR = 0x31;   // sensor 1 = izquierdo, sensor 2 = derecho // MEDIR
constexpr uint8_t MPU_ADDR = 0x68;                      // AD0 a GND

// Comprobacion al compilar: ningun GPIO repetido y ninguna salida en un pin de solo entrada (34-39).
constexpr gpio_num_t OUTPUT_PINS[] = {N20L_PWM, N20L_IN1, N20L_IN2, N20R_PWM, N20R_IN1, N20R_IN2, WINCH_PWM,
                                      WINCH_IN1, WINCH_IN2, SERVO_PIN, LED_PIN, I2C_SDA, I2C_SCL, TOF1_XSHUT,
                                      TOF2_XSHUT};
constexpr gpio_num_t INPUT_PINS[] = {ENC_L_A, ENC_L_B, ENC_R_A, ENC_R_B, ENC_W_A, ENC_W_B, LATCH_PIN, START_PIN};
constexpr bool pinsOk()
{
    uint64_t used = 0;
    for (gpio_num_t p : OUTPUT_PINS) {
        if (p < 0 || p >= 34 || ((used >> p) & 1)) return false;
        used |= 1ULL << p;
    }
    for (gpio_num_t p : INPUT_PINS) {
        if (p == GPIO_NUM_NC) continue;
        if (p < 0 || p >= 40 || ((used >> p) & 1)) return false;
        used |= 1ULL << p;
    }
    return true;
}
static_assert(pinsOk(), "config.hpp: GPIO repetido o salida en un pin de solo entrada");

// ------------------------------------------------------------------ LEDC
constexpr ledc_timer_t MOTOR_TIMER = LEDC_TIMER_0;      // 20 kHz para los 3 motores
constexpr ledc_timer_bit_t MOTOR_PWM_BITS = LEDC_TIMER_10_BIT;
constexpr uint32_t MOTOR_PWM_HZ = 20000;
constexpr ledc_timer_t SERVO_TIMER = LEDC_TIMER_1;      // 50 Hz para el servo
constexpr ledc_timer_bit_t SERVO_PWM_BITS = LEDC_TIMER_14_BIT;
constexpr ledc_channel_t CH_N20L = LEDC_CHANNEL_0, CH_N20R = LEDC_CHANNEL_1,
                         CH_WINCH = LEDC_CHANNEL_2, CH_SERVO = LEDC_CHANNEL_3;
constexpr uint32_t SERVO_MIN_US = 500, SERVO_MAX_US = 2400;

// ------------------------------------------------------------------ ToF
constexpr uint32_t TOF_BUDGET_US = 33000;          // ~33 ms por medida (dos sensores ~ 15 Hz)
constexpr float TOF_SEPARATION_MM = 80.0f;         // entre los dos sensores
constexpr float TOF_FRONT_OFFSET_MM = 5.4f;        // sensor adelantado respecto al frente del chasis (CAD)
constexpr float TOF_MAX_MM = 1200.0f;              // sin lectura = "libre"
constexpr float TOF_FILTER = 0.5f;                 // EMA (1 = sin filtro)

// ------------------------------------------------------------------ IMU
constexpr float COMP_ALPHA = 0.98f;                // filtro complementario
constexpr float FREEFALL_G = 0.35f;
constexpr float IMPACT_G = 2.5f;                   // |a| que se considera aterrizaje
constexpr float LAND_MAX_TILT_DEG = 35.0f;         // como el sim: mas inclinado = fallo

// ------------------------------------------------------------------ patas / navegacion
constexpr float PARK_CRANK_RAD = 0.0f;             // 0 = como arranca (patas aparcadas, encoders a 0)
constexpr float PARK_DUTY = 0.6f;
constexpr float PARK_TOL_RAD = 0.05f;
constexpr float PHASE_RAD = 3.14159265f;           // manivelas desfasadas media vuelta
constexpr float PHASE_KP = 1.5f;
constexpr float DIST_PER_CRANK_REV_M = 0.062f;     // sim: ~82 mm/s a ~79 rpm                    // MEDIR

constexpr float CRUISE = 0.8f;                     // duty de avance
constexpr float SLOW = 0.45f;
constexpr float TURN = 0.6f;
constexpr bool  USE_YAW_HOLD = true;
constexpr float YAW_HOLD_KP = 0.8f, YAW_HOLD_MAX = 0.3f;

// ------------------------------------------------------------------ mision
constexpr float OBSTACLE_MM = 250.0f;              // mas cerca que esto = bloqueado
constexpr float RISER_DETECT_MM = 350.0f;          // "riser" solo si ambos ToF ven menos que esto
constexpr float RISER_DIFF_MM = 60.0f;             // y se parecen (superficie plana)
constexpr float FIRE_GAP_MIN_MM = 180.0f, FIRE_GAP_MAX_MM = 210.0f;   // ventana de salto del sim
constexpr float ALIGN_ANGLE_TOL_RAD = 0.05f;       // ~3 grados
constexpr int   ALIGN_STABLE_CYCLES = 8;           // a 20 Hz
constexpr float AVOID_MIN_TURN_S = 0.5f, AVOID_TURN_TIMEOUT_S = 6.0f, AVOID_FWD_S = 1.5f;
constexpr float APPROACH_TIMEOUT_S = 90.0f, ALIGN_TIMEOUT_S = 25.0f, PARK_TIMEOUT_S = 10.0f;
constexpr float ARM_TIMEOUT_S = 25.0f, REWIND_TIMEOUT_S = 25.0f;
constexpr float FLIGHT_TIMEOUT_S = 4.0f, LAND_SETTLE_S = 1.0f;

// ------------------------------------------------------------------ verificar escalera (SCAN) y rodear (SIDESTEP)
// Portado de scaler_ws (scaler_sim_node.cpp). Los ciclos son a 20 Hz (alli a 50 Hz).
constexpr bool  VERIFY_STAIRS = true;              // false: salta ante cualquier superficie que parezca plana
constexpr float SCAN_ANGLE_RAD = 0.4363f;          // 25 grados a cada lado
constexpr float SCAN_TOL_MM = 35.0f;               // error maximo frente a un muro plano                // MEDIR
constexpr float TOF_X_MM = 71.5f;                  // ToF por delante del centro de giro (CAD)
constexpr int   SCAN_SETTLE_CYCLES = 8;            // 0.4 s parado antes de medir
constexpr float SCAN_TIMEOUT_S = 40.0f;
constexpr float YAW_TOL_RAD = 0.05f;               // giro en sitio a un rumbo
constexpr float YAW_TURN_KP = 2.0f, YAW_TURN_MIN = 0.3f, YAW_TURN_MAX = 0.5f;   // duty            // MEDIR
constexpr float SIDESTEP_TURN_RAD = 1.5708f;
constexpr float SIDESTEP_DIST_M = 0.22f;           // media anchura del robot (0.122) + obstaculo
constexpr float SIDESTEP_MAX_WALK_S = 6.0f;        // ~3.4 s nominales; tope si los encoders miden de menos
constexpr int   SIDESTEP_SETTLE_CYCLES = 4;        // 0.2 s
constexpr float SIDESTEP_PHASE_TIMEOUT_S = 20.0f;
constexpr int   MAX_SIDESTEPS = 3;

// ------------------------------------------------------------------ salto (winch por tiempo + microswitch)
// El encoder del winch de momento solo se lee y se registra en el log (ver README): sirve para calibrar.
// true: tensa hasta que clica el microswitch (con timeout). false: tensa un tiempo fijo calculado a mano.
constexpr bool  WINCH_USE_SWITCH = true;
constexpr uint32_t WINCH_LOAD_FIXED_MS = 4000;     // solo si WINCH_USE_SWITCH = false                // MEDIR
constexpr float WINCH_LOAD_DUTY = 0.6f;            // tensar                                     // MEDIR
constexpr float WINCH_SLACK_DUTY = 0.4f;           // aflojar
constexpr uint32_t WINCH_LOAD_TIMEOUT_MS = 12000;  // nunca calar el motor
constexpr uint32_t WINCH_LOAD_NOMINAL_MS = 5000;   // solo para estimar la posicion del carro
constexpr uint32_t WINCH_SLACK_MS = 600;           // tiempo aflojando tras el click                // MEDIR
constexpr uint32_t WINCH_SETTLE_MS = 300;
constexpr int      WINCH_RETRIES = 2;
constexpr float SERVO_REST_DEG = 90.0f;            // gancho cerrado                             // MEDIR
constexpr float SERVO_FIRE_DEG = 125.0f;           // +35 grados: suelta el gancho (signo: probar)
constexpr uint32_t FIRE_HOLD_MS = 300;
constexpr float CARRIAGE_STROKE_M = 0.081f;        // recorrido (solo para joint_states)

// ------------------------------------------------------------------ ROS (solo publica)
constexpr uint32_t PUB_TICK_MS = 20;               // 50 Hz base
constexpr uint32_t PUB_JOINT_EVERY = 4;            // ~12 Hz
constexpr uint32_t PUB_ODOM_EVERY = 5;             // 10 Hz
constexpr uint32_t PUB_RANGE_EVERY = 5;            // 10 Hz
constexpr uint32_t PUB_STATE_EVERY = 25;           // 2 Hz

}  // namespace cfg
}  // namespace scaler
