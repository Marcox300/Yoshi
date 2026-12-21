# firmware_sim

Simula en el PC el código real de [`yoshi_firmware`](../yoshi_firmware) (misión, tracción, encoders, lanzador,
detector de obstáculos, odometría, actitud) antes de flashear. No necesita ESP-IDF ni ROS.

```bash
make && ./sim              # todos los escenarios; sale con 1 si alguno no acaba como se espera
./sim "narrow box" -v      # solo los escenarios que contienen ese texto, con los logs del firmware
DBG=1 ./sim "wall ahead"   # además, estado, ToF, duty y encoders cada 0,5 s
SIM_DEADBAND=0.78 ./sim    # motores que no se mueven con duty < 0,78 (por defecto 0,2)
```

- `stubs/` sustituye ESP-IDF y FreeRTOS (GPIO, LEDC, PCNT, temporizador, mutex, logs). No compila
  `RosBridge`, I2C, ToF, GY-85 ni `tasks.cpp`: el bucle de `run()` copia el cuerpo de `controlTask`.
- El modelo del robot es aproximado: velocidad de manivela proporcional al duty con zona muerta, giro diferencial,
  ToF como un rayo por sensor (el VL53L0X real tiene un cono de ~25°), IMU con el giro, caída libre e impacto.
  Los ToF simulados reproducen los errores medidos en banco (inverso de las tablas de `config.hpp`).
- Los tiempos son orientativos. Sirve para ver que la lógica llega a DONE, no para ajustar ganancias.
- Escenarios en `main()` de `sim.cpp` (paredes y cajas como segmentos, ángulo inicial, pulsaciones del botón).

El gemelo de Gazebo (`simulation/yoshi_ws`) tiene su propia copia de la misión en `yoshi_sim_node.cpp`: no prueba
este código.
