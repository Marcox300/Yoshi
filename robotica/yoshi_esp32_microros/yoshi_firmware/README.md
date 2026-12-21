# yoshi_firmware

ESP-IDF 5.5 o 6.1 + micro-ROS (Jazzy). Misión autónoma (acercarse, esquivar, cuadrarse al riser, aparcar patas,
saltar, recargar) y telemetría para el gemelo digital. **Solo publica topics.**

## Antes de compilar
1. Copia `vl53l0x.h` a `include/` y `vl53l0x.c` a `src/` (de `electronics/prueba_electronica/main/`).
2. `idf.py set-target esp32` y `idf.py menuconfig` -> micro-ROS Settings (WiFi, IP del agente, puerto 8888).
3. Ajusta `include/yoshi/config.hpp` (líneas `// MEDIR`): signo de cada ITR9608, tiempos del winch y ángulos del servo.

## FreeRTOS
`startTasks()` crea cuatro tareas fijadas a dos cores. Las tareas del robot (control, IMU y ToF) usan el core 1; la tarea de micro-ROS (`uros`) usa su propio core, el core 0, separada de las tareas de sensado y actuación. El trabajo de red/WiFi también se ejecuta en el core 0. Las prioridades son numéricas: un número mayor tiene prioridad más alta.

| Tarea | Prioridad | Periodo / comportamiento | Responsabilidad |
|---|---:|---|---|
| `control` | 8 | 10 ms (100 Hz), con `vTaskDelayUntil` | Actualiza tracción, salto, odometría y LED; ejecuta la misión cada 5 ciclos (20 Hz). |
| `tof` | 7 | Lee ambos sensores en secuencia y espera 5 ms | Actualiza las distancias usadas para detectar obstáculos y verificar la escalera. Las lecturas son bloqueantes y en largo alcance (`TOF_LONG_RANGE`) cada sensor tarda unos 60 ms; por ello la frecuencia efectiva es menor que la del control. |
| `imu` | 6 | 10 ms (100 Hz), con `vTaskDelayUntil`, pila 4096 | Lee la GY-85 (ADXL345 + ITG-3205), guarda la muestra y su marca de tiempo, y resetea el bus I2C si se ha colgado. |
| `uros` | `CONFIG_MICRO_ROS_APP_TASK_PRIO` (5 en la configuración comentada) | Publica con periodo base de 20 ms (50 Hz); reintenta conexión cada 2 s si no encuentra agente | Publica telemetría y gestiona conexión y reconexión micro-ROS. |

Los datos que comparten las tareas pasan por `RobotState`, protegido con un mutex: las tareas de sensores escriben muestras y el control escribe el estado calculado; ROS toma una copia para publicar. `vTaskDelayUntil` mantiene el ritmo periódico de control e IMU. El periodo de 50 Hz de ROS es la cadencia base; si publicar o sincronizar tarda más, la tarea puede demorarse.

En el core 1, control tiene la prioridad más alta porque acciona motores y mecanismos con un ciclo de 10 ms. También lee los contadores PCNT de los encoders al ejecutar `DriveTrain::update()`; los encoders no son tareas separadas y PCNT cuenta flancos por hardware sin esperar a que corra el control. ToF va a continuación porque sus distancias son necesarias para detectar obstáculos y verificar la escalera; la IMU queda después y sigue ejecutándose a 100 Hz cuando está lista. micro-ROS está fijado al core 0 para separar publicación y reconexión del control del robot; comparte ese core con el trabajo de red/WiFi. La prioridad no reduce el tiempo de medición: cada lectura ToF puede bloquear unos 60 ms, así que la tarea no produce datos a 100 Hz aunque tenga prioridad alta.

## Bus I2C compartido (2 ToF + GY-85)
Las tareas `imu` y `tof` usan el mismo bus. El driver `i2c_master` de ESP-IDF serializa las transacciones (una cada
vez, con un mutex por bus), así que no se mezclan; lo que cambia es el tiempo: una lectura de la IMU puede esperar a
que termine la transacción ToF en curso. Estimación a 100 kHz: IMU (6 + 8 bytes en dos lecturas, 100 Hz) ~20 % del bus; cada medida ToF
en largo alcance ~17 ms de bus en ~65 ms (configuración, sondeo cada 2 ms y lectura de 12 bytes), ~26 %. Total ~45 %.
- Cada `I2C_STATS_PERIOD_MS` (5 s) la tarea `imu` saca por el monitor serie: lecturas IMU, tiempo medio y máximo de
  cada una (incluida la espera al ToF; ~2 ms y ~4 ms esperados), errores, ciclos ToF (dos sensores; ~130 ms esperados),
  lecturas ToF sin valor y resets del bus. `idf.py monitor` y busca `I2C:`.
- Si un driver ve el controlador colgado (`ESP_ERR_INVALID_STATE` / `ESP_ERR_TIMEOUT`, p. ej. por ruido de los
  motores), la tarea `imu` resetea el bus (`i2c_master_bus_reset`, como mucho cada 500 ms).
- Si el máximo de la IMU pasa de ~8 ms o hay errores, prueba `I2C_HZ = 400000` en `config.hpp` (los tres chips lo
  admiten; necesita pull-ups externos de 4,7-10 kΩ, que suelen llevar las placas de los sensores).

## Pines
Definidos en `include/yoshi/config.hpp`; si se repite un GPIO o se pone una salida en 34-39, no compila.

| Conexión | GPIO |
|---|---|
| TB6612FNG_1, N20_1 izquierdo: PWMA / AIN1 / AIN2 | **21** / 26 / 27 |
| TB6612FNG_1, N20_2 derecho: PWMB / BIN1 / BIN2 | 18 / 19 / 23 |
| TB6612FNG_2, winch JGA25-370: PWMA / AIN1 / AIN2 | 4 / 5 / 2 |
| ITR9608 rueda izquierda: salida colector | **36 (VP)** |
| ITR9608 rueda derecha: salida colector | **34** |
| SG90: señal | 13 |
| I2C (2 ToF + GY-85): SDA / SCL | **32** / 22 |
| XSHUT ToF 1 / ToF 2 | 16 / 17 |
| KW12-3 (final de carrera) | Sin asignar (`GPIO_NUM_NC`) |
| LED de estado | 12 |
| Inicio / parada: botón BOOT de la placa | **0** |

- Los dos ITR9608 y su PCNT de un canal siguen `electronics/prueba_electronica/main/main.c`. El **botón** usa BOOT (GPIO0), porque GPIO23 es BIN2.
- Drivers: VCC y STBY a 3,3 V, VM a la batería, GND común. El canal B de TB6612FNG_2 va sin conectar.
- Los ITR9608 son de un solo canal: izquierdo GPIO36 y derecho GPIO34, con pull-up externo de 10 kΩ a 3,3 V en cada colector. Ninguno de esos GPIO tiene pull-up interno. Alimenta los sensores a 3,3 V, nunca a 5 V.
- El final de carrera no está conectado ni se lee por ahora. El mecanismo se considera cargado al arrancar; las cargas posteriores usan `WINCH_LOAD_FIXED_MS`.

### Comprobar los encoders (patas en el aire)
1. Con orden de avance, `crank_l_slot` y `crank_r_slot` en `joint_states` deben aumentar; en retroceso deben disminuir. Si el signo queda al revés, cambia `ENC_L_INVERT` o `ENC_R_INVERT`.
2. Cada ITR9608 cuenta un flanco ascendente por hueco. Con 20 huecos, el índice va de 0 a 19: al avanzar desde 19 vuelve a 0 y al retroceder desde 0 pasa a 19. El ángulo continuo `crank_l`/`crank_r` conserva los pulsos firmados para la odometría.
3. La señal es de un canal y no detecta el sentido. El firmware firma cada delta de PCNT con el último duty ordenado para esa rueda; en parada deja de sumar pulsos.

## Uso
- Arranque: la mision empieza sola `AUTO_START_DELAY_S` (3 s) despues de llegar a IDLE tras encender; el interruptor
  de alimentacion hace de boton de inicio. Solo una vez por encendido: tras DONE o ERROR, apaga y enciende (o usa el
  boton). Deja el robot quieto al encender: el giroscopio se calibra ~2 s. `AUTO_START=false` vuelve al boton.
- Boton BOOT de la placa (GPIO 0; `START_PIN` en config), opcional. No lo mantengas pulsado al encender. Pulsar en IDLE
  inicia la mision; pulsar en marcha la para (ERROR, motores libres); pulsar en DONE/ERROR la reinicia (y espera otra
  pulsacion en IDLE).
- El mecanismo arranca en estado cargado (`READY`) y el final de carrera queda sin asignar. Tras un salto, el winch vuelve a cargar durante `WINCH_LOAD_FIXED_MS` (`WINCH_USE_SWITCH=false`) y luego afloja `WINCH_SLACK_MS`. Ajusta esos tiempos en banco. No hay encoder en el winch.
- Para tu propio control desde main: `robot.autoMission = false`.

- Calibracion de los ToF: `TOF_L_RAW` / `TOF_R_RAW` -> `TOF_REAL` en `config.hpp` (lectura cruda frente a una pared
  a distancias conocidas; se interpola por tramos). 10 mm de diferencia sin corregir dejan el robot ~7 grados torcido.
  Si mueves un sensor, vuelve a medir. Prueba la logica antes de flashear con [`firmware_sim`](../firmware_sim).
- `DRIVE_MIN_DUTY` (0,8; `CRUISE` 1,0): duty minimo de traccion; las patas necesitan 80-100 %. Cualquier orden menor (giros lentos de ALIGN/SCAN, la rueda que
  frena el bloqueo de fase) se sube a ese valor; por debajo los N20 zumban sin mover las patas y ALIGN se quedaba
  quieto hasta su timeout. Mídelo: baja la potencia en `pc_control_motores` hasta que el robot no gire en sitio y suma 0,05.
- ToF mas robustos (`ObstacleDetector`): mediana de las 3 ultimas lecturas de cada sensor (quita picos sueltos),
  un sensor sin lectura conserva la ultima hasta `TOF_HOLD_READINGS` lecturas, y si el sensor dudoso (el derecho,
  inclinado: `TOF_TRUST_LEFT = true`) ve mas de `TOF_DISAGREE_MM` (100 mm parado) mas cerca que el fiable se toma
  como suelo y se usa el fiable para los dos hasta que vuelvan a coincidir; mientras, ALIGN usa el rumbo de APPROACH.
  Andando el chasis cabecea y el dudoso ve el suelo mas a menudo: el umbral baja a `TOF_DISAGREE_MOVING_MM` (60 mm)
  mientras las patas se mueven y 0,3 s despues. El log marca `L/R 1200/220 mm (derecho ignorado)`. Si el dudoso ve
  el suelo *siempre* no hay arreglo por software (cerca del riser su lectura parece una pared): enderezalo.
- En ALIGN el monitor serie saca cada 0,5 s `ALIGN L/R ... gap ... rumbo ... v ... w ...`: distancias, error de rumbo
  y ordenes de avance (v) y giro (w), antes de aplicar `DRIVE_MIN_DUTY`.
- ALIGN se cuadra con el giroscopio: promedia el rumbo de la pared (yaw - angulo de los ToF) y gira hasta él mientras
  ajusta la distancia. Si un ToF ve >150 mm mas lejos que el otro durante 1 s, es un obstaculo estrecho -> SIDESTEP.
- Antes de aparcar y saltar comprueba que lo que tiene delante es la escalera (SCAN): mide girando +25, -25 y 0 grados.
  Si no encaja con un muro plano, lo rodea (SIDESTEP: gira 90 grados, avanza 22 cm, vuelve al rumbo) y se acerca otra
  vez; a la cuarta, ERROR. Los 22 cm salen de los encoders: calibra antes su escala. `VERIFY_STAIRS=false` lo desactiva.

## Topics (/yoshi)
imu/data, range/left, range/right, joint_states (crank_l, crank_r, carriage*, latch_servo, crank_l_slot, crank_r_slot), odom, mission/state, jump/state.
(*carriage es una estimación por estado/tiempo: no hay sensor)

## Estados (Int8)
mission: 0 INIT, 1 IDLE, 2 APPROACH, 3 AVOID, 4 ALIGN, 5 PARK, 6 ARM, 7 FIRE, 8 FLIGHT, 9 LAND_CHECK, 10 REWIND, 11 DONE, 12 ERROR, 13 SCAN, 14 SIDESTEP
jump: 0 UNKNOWN, 1 LOADING, 2 SLACKING, 3 READY, 4 FIRING, 5 AIRBORNE, 6 FAULT
