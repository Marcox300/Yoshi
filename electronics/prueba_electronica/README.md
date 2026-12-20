# Pruebas independientes de sensores

El proyecto permite compilar y flashear una prueba cada vez con `PRUEBA_SENSOR`:

| Selección | Código | Conexiones específicas |
|---|---|---|
| `tof_izq` | `tests/tof_single_main.c` | XSHUT izquierdo GPIO16; SDA GPIO32; SCL GPIO22 |
| `tof_der` | `tests/tof_single_main.c` | XSHUT derecho GPIO17; SDA GPIO32; SCL GPIO22 |
| `gy85` | `tests/imu_main.c` | SDA GPIO32; SCL GPIO22 |
| `bus_i2c` | `tests/i2c_bus_main.c` | Los dos ToF y la GY-85 juntos; sin motores ni micro-ROS |
| `principal` | `main/main.c` | Motores, ToF y GY-85 integrados |

Activa ESP-IDF y entra en este directorio. Para probar un sensor, ejecuta, por ejemplo:

```bash
idf.py -DPRUEBA_SENSOR=tof_izq build
idf.py -DPRUEBA_SENSOR=tof_izq -p /dev/ttyUSB0 flash monitor
```

Usa `tof_der` o `gy85` para las otras pruebas.

Para comprobar si los tres módulos funcionan simultáneamente en el mismo bus, sin
la electrónica de motores ni micro-ROS, usa `bus_i2c`:

```bash
idf.py -DPRUEBA_SENSOR=bus_i2c build
idf.py -DPRUEBA_SENSOR=bus_i2c -p /dev/ttyUSB0 flash monitor
```

Si `bus_i2c` detecta todos los sensores, pero `principal` no, el fallo está en la
integración del firmware. Si también falla con los módulos juntos, revisa cableado,
alimentación común y pull-ups del bus.

Para volver al firmware integrado de motores:

```bash
idf.py -DPRUEBA_SENSOR=principal build
idf.py -DPRUEBA_SENSOR=principal -p /dev/ttyUSB0 flash monitor
```

Cada VL53L0X se prueba solo en su dirección inicial `0x29`; mantén apagado/desconectado el otro ToF durante esa prueba. Los sensores I2C comparten SDA GPIO32, SCL GPIO22 y GND común.

En el firmware `principal` se conectan dos ITR9608 (uno por rueda N20): izquierdo colector (pin 3) a GPIO34 y pull-up externo de 10 kΩ a 3V3; derecho colector (pin 3) a GPIO36/VP y pull-up externo de 10 kΩ a 3V3. En ambos: ánodo LED IR (pin 1) a 3V3 mediante 330 Ω; cátodo (pin 2) y emisor del fototransistor (pin 4) a GND. GPIO34/GPIO36 son solo entrada y no tienen pull-up interno. Con 20 huecos, el monitor convierte 20 pulsos en una vuelta del disco y calcula RPM; al ser una sola señal por rueda, no detecta por sí sola el sentido.

LEDs de estado del robot en el firmware `principal` (cada LED lleva su propia resistencia de 330 Ω en serie, con el cátodo a GND): GPIO33 es el LED de marcha, fijo al avanzar/retroceder y parpadeando cuando las órdenes de las ruedas indican giro; GPIO14 es el LED de encendido y se activa al iniciar la aplicación ESP32. El LED opcional de estado micro-ROS continúa en GPIO12.
