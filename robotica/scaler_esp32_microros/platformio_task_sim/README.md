# Simulación nativa de tareas FreeRTOS

Este proyecto usa el entorno `native` de PlatformIO y corre en el ordenador; no requiere placa ESP32. Modela la planificación de tareas, pero no ejecuta FreeRTOS ni enlaza el firmware real.

## Qué simula

| Tarea | Core modelado | Prioridad | Modelo |
|---|---:|---:|---|
| `control` | 1 | 8 | Trabajo de CPU cada 10 ms |
| `ToF` | 1 | 7 | Dos sensores en secuencia; espera de conversión entre lecturas y pausa entre pares |
| `IMU` | 1 | 6 | Trabajo de CPU cada 10 ms |
| `uROS` | 0 | 5 | Trabajo de CPU cada 20 ms |

El modelo sigue los ritmos y el flujo de `scaler_firmware/src/tasks.cpp`: control e IMU a 100 Hz, misión cada cinco ciclos de control, ToF secuencial y uROS con base de 50 Hz. También refleja que `vl53l0x_read_single()` sondea la conversión con esperas de 1–2 ms, y que publica IMU en cada tick ROS, joints cada 4, odom/rangos cada 5 y estados cada 25.

La medición ToF usa el presupuesto de 33 ms de `TOF_BUDGET_US`; entre sondeos el driver hace `vTaskDelay(2 ms)`. El modelo suma 1 ms estimado de CPU por sondeo, así que los sondeos simulados quedan separados unos 3 ms y la espera deja ejecutar otras tareas. Para los encoders ITR9608 se simulan dos discos de 20 huecos, pulsos según el sentido de mando y posición modular 0–19. Por defecto ambos reciben avance y cambian a retroceso en t=500 ms; el modelo supone 20 pulsos/s. Como el firmware no especifica duración de CPU para las funciones de control, I2C o publicación, se usan estimaciones configurables: control 2 ms, misión añade 1 ms cada cinco ciclos, IMU 1 ms, ToF 1 ms por lanzamiento/sondeo/lectura y uROS 2 ms. La salida es un diagrama de ocupación, con un carácter por ms (`C` control, `T` ToF, `I` IMU, `U` uROS, `.` core ocioso); el modo detallado marca publicaciones, preempciones y pulsos.

El encoder **no tiene una tarea FreeRTOS propia ni prioridad separada**: PCNT cuenta los flancos por hardware y `DriveTrain::update()` lee ambos contadores dentro de `controlTask` (prioridad 8, core 1), cada 10 ms. Por eso la línea temporal no añade una letra `E`; ese trabajo queda incluido en `C`. En modo `--events`, cada liberación de control identifica esa lectura. Las prioridades en core 1 son control 8 > ToF 7 > IMU 6. La prioridad del control gobierna cuándo se actualizan los ángulos y slots, pero PCNT registra los flancos por hardware aunque control esté temporalmente ocupado.

Puedes ajustar los supuestos con `--duration MS`, `--control-cpu MS`, `--mission-extra MS`, `--imu-cpu MS`, `--tof-cpu MS`, `--tof-budget MS`, `--tof-poll MS`, `--ros-cpu MS`, `--tof-gap MS`, `--encoder-pps N`, `--left-dir -1|0|1`, `--right-dir -1|0|1` y `--reverse-at MS` (negativo para no invertir). `--events` muestra también los despachos, sondeos, publicaciones, preempciones y pulsos ITR9608.

Se supone que micro-ROS ya está conectado. Los comandos de los motores son un escenario sintético separado de la misión real; el simulador no modela mecánica ni calcula pulsos desde PWM. No modela el tiempo variable de WiFi, reconexiones, sincronización de hora, interrupciones ni los tiempos reales de I2C; los costes CPU son estimados, no medidos.

## Comprobación

Sirve para comprobar visualmente si, con estos tiempos supuestos, las tareas caben en sus periodos y cómo se reparten los cores. No verifica el firmware ni mide el ESP32; para eso hay que usar tiempos medidos y probar en la placa.

## Uso desde VS Code

1. Instala y habilita la extensión **PlatformIO IDE**.
2. Usa **File → Open Folder…** y abre exactamente `robotica/scaler_esp32_microros/platformio_task_sim`, la carpeta que contiene `platformio.ini`.
3. En la vista **PlatformIO** de la barra lateral, despliega **PROJECT TASKS → native** y pulsa **Build**. El resultado debe terminar en `SUCCESS`.
4. Abre **Terminal → New Terminal**. La terminal debe quedar en `platformio_task_sim`.
5. Ejecuta el programa. En esta máquina `pio` no está en el `PATH`, así que usa la ruta completa del Core de PlatformIO:

   ```sh
   ~/.platformio/penv/bin/platformio run -t exec
   ```

   `exec` compila si hace falta y luego ejecuta la simulación; el diagrama aparece en esa terminal.

Para simular un segundo y mostrar también los eventos detallados:

```sh
~/.platformio/penv/bin/platformio run -t exec --program-arg=--duration --program-arg=1000 --program-arg=--events
```

Para probar el wrap de 0–19 con una vuelta larga y un cambio de sentido a mitad:

```sh
~/.platformio/penv/bin/platformio run -t exec --program-arg=--duration --program-arg=2500 --program-arg=--reverse-at --program-arg=1250 --program-arg=--events
```

Si `platformio` o `pio` ya funciona directamente en tu terminal, puedes sustituir la ruta completa por ese comando.

`src/esp32_freertos_example.cpp` conserva el ejemplo anterior para ESP32; el entorno nativo compila únicamente `src/main.cpp`.
