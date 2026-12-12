# scaler_firmware

ESP-IDF 5.5 + micro-ROS (Jazzy). Misión autónoma (acercarse, esquivar, cuadrarse al riser, aparcar patas,
saltar, recargar) y telemetría para el gemelo digital. **Solo publica topics.**

## Antes de compilar
1. Copia `vl53l0x.h` a `include/` y `vl53l0x.c` a `src/` (de `electronics/prueba_electronica/main/`).
2. `idf.py set-target esp32` y `idf.py menuconfig` -> micro-ROS Settings (WiFi, IP del agente, puerto 8888).
3. Ajusta `include/scaler/config.hpp` (líneas `// MEDIR`): pines de los encoders ópticos, pulsos/vuelta, tiempos del winch, ángulos del servo.

## Uso
- Boton en GPIO 23 (a GND; `START_PIN` en config). Pulsar en IDLE inicia la mision; pulsar en marcha la para (ERROR, motores libres); pulsar en DONE/ERROR la reinicia.
- Winch sin encoder: `WINCH_USE_SWITCH=true` tensa hasta el click del KW12-3 (con timeout); `false` tensa `WINCH_LOAD_FIXED_MS`. En ambos casos se afloja `WINCH_SLACK_MS`. Calcula estos tiempos a mano en banco.
- Para tu propio control desde main: `robot.autoMission = false`.

## Topics (/scaler)
imu/data, range/left, range/right, joint_states (crank_l, crank_r, carriage*, latch_servo), odom, mission/state, jump/state.
(*carriage es una estimación por estado/tiempo: no hay sensor)

## Estados (Int8)
mission: 0 INIT, 1 IDLE, 2 APPROACH, 3 AVOID, 4 ALIGN, 5 PARK, 6 ARM, 7 FIRE, 8 FLIGHT, 9 LAND_CHECK, 10 REWIND, 11 DONE, 12 ERROR
jump: 0 UNKNOWN, 1 LOADING, 2 SLACKING, 3 READY, 4 FIRING, 5 AIRBORNE, 6 FAULT
