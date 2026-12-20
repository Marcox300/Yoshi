# scaler_firmware

ESP-IDF 5.5 + micro-ROS (Jazzy). Misión autónoma (acercarse, esquivar, cuadrarse al riser, aparcar patas,
saltar, recargar) y telemetría para el gemelo digital. **Solo publica topics.**

## Antes de compilar
1. Copia `vl53l0x.h` a `include/` y `vl53l0x.c` a `src/` (de `electronics/prueba_electronica/main/`).
2. `idf.py set-target esp32` y `idf.py menuconfig` -> micro-ROS Settings (WiFi, IP del agente, puerto 8888).
3. Ajusta `include/scaler/config.hpp` (líneas `// MEDIR`): pulsos/vuelta y signo de los encoders, tiempos del winch, ángulos del servo.

## Pines
Definidos en `include/scaler/config.hpp`; si se repite un GPIO o se pone una salida en 34-39, no compila.

| Conexión | GPIO |
|---|---|
| TB6612FNG_1, N20_1 izquierdo: PWMA / AIN1 / AIN2 | **21** / 26 / 27 |
| TB6612FNG_1, N20_2 derecho: PWMB / BIN1 / BIN2 | 18 / 19 / 23 |
| TB6612FNG_2, winch JGA25-370: PWMA / AIN1 / AIN2 | 4 / 5 / 2 |
| Encoder N20_1: A / B | **34** / 33 |
| Encoder N20_2: A / B | 14 / 15 |
| Encoder JGA25-370: A / B | 36 / 39 |
| SG90: señal | 13 |
| I2C (2 ToF + MPU6050): SDA / SCL | **32** / 22 |
| XSHUT ToF 1 / ToF 2 | 16 / 17 |
| KW12-3 (final de carrera) | Sin asignar (`GPIO_NUM_NC`) |
| LED de estado | 12 |
| Inicio / parada: botón BOOT de la placa | **0** |

- El pinout sigue `electronics/prueba_electronica/tests/dos_motores_uros_main.c`. El **botón** usa BOOT (GPIO0), porque GPIO23 es BIN2.
- Drivers: VCC y STBY a 3,3 V, VM a la batería, GND común. El canal B de TB6612FNG_2 va sin conectar.
- GPIO34, 36 y 39 no tienen pull-up interno. Pon 4,7k a 3,3 V en GPIO34 (encoder N20_1, fase A), y también en 36/39
  si el encoder del JGA es de colector abierto. Alimenta los encoders a 3,3 V, nunca a 5 V.
- El final de carrera no está conectado ni se lee por ahora. El mecanismo se considera cargado al arrancar; las cargas posteriores usan `WINCH_LOAD_FIXED_MS`.

### Comprobar los encoders (patas en el aire)
1. Con duty positivo, `crank_l` y `crank_r` en `joint_states` deben **subir**. Si bajan, cambia `ENC_L_INVERT` /
   `ENC_R_INVERT`: con el signo mal, aparcar las patas no converge y la misión acaba en ERROR.
2. Una vuelta de manivela debe sumar 6,28 rad. Si no, corrige `ENC_PULSES_PER_MOTOR_REV` o `N20_GEAR_RATIO`
   (los valores actuales, 7 y 298, son estimaciones).

## Uso
- Boton BOOT de la placa (GPIO 0; `START_PIN` en config). No lo mantengas pulsado al encender. Pulsar en IDLE inicia la mision; pulsar en marcha la para (ERROR, motores libres); pulsar en DONE/ERROR la reinicia.
- El mecanismo arranca en estado cargado (`READY`) y el final de carrera queda sin asignar. Tras un salto, el winch vuelve a cargar durante `WINCH_LOAD_FIXED_MS` (`WINCH_USE_SWITCH=false`) y luego afloja `WINCH_SLACK_MS`. Ajusta esos tiempos en banco. El encoder del winch no controla nada todavía: el log `jump` muestra los ticks de cada fase para calibrar.
- Para tu propio control desde main: `robot.autoMission = false`.

- Antes de aparcar y saltar comprueba que lo que tiene delante es la escalera (SCAN): mide girando +25, -25 y 0 grados.
  Si no encaja con un muro plano, lo rodea (SIDESTEP: gira 90 grados, avanza 22 cm, vuelve al rumbo) y se acerca otra
  vez; a la cuarta, ERROR. Los 22 cm salen de los encoders: calibra antes su escala. `VERIFY_STAIRS=false` lo desactiva.

## Topics (/scaler)
imu/data, range/left, range/right, joint_states (crank_l, crank_r, carriage*, latch_servo), odom, mission/state, jump/state.
(*carriage es una estimación por estado/tiempo: no hay sensor)

## Estados (Int8)
mission: 0 INIT, 1 IDLE, 2 APPROACH, 3 AVOID, 4 ALIGN, 5 PARK, 6 ARM, 7 FIRE, 8 FLIGHT, 9 LAND_CHECK, 10 REWIND, 11 DONE, 12 ERROR, 13 SCAN, 14 SIDESTEP
jump: 0 UNKNOWN, 1 LOADING, 2 SLACKING, 3 READY, 4 FIRING, 5 AIRBORNE, 6 FAULT
