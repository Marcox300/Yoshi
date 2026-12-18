# Pruebas independientes de sensores

El proyecto permite compilar y flashear una prueba cada vez con `PRUEBA_SENSOR`:

| Selección | Código | Conexiones específicas |
|---|---|---|
| `tof_izq` | `tests/tof_single_main.c` | XSHUT izquierdo GPIO16; SDA GPIO25; SCL GPIO22 |
| `tof_der` | `tests/tof_single_main.c` | XSHUT derecho GPIO17; SDA GPIO25; SCL GPIO22 |
| `gy85` | `tests/imu_main.c` | SDA GPIO25; SCL GPIO22 |
| `principal` | `main/main.c` | Motores, ToF y GY-85 integrados |

Activa ESP-IDF y entra en este directorio. Para probar un sensor, ejecuta, por ejemplo:

```bash
idf.py -DPRUEBA_SENSOR=tof_izq build
idf.py -DPRUEBA_SENSOR=tof_izq -p /dev/ttyUSB0 flash monitor
```

Usa `tof_der` o `gy85` para las otras pruebas. Para volver al firmware integrado de motores:

```bash
idf.py -DPRUEBA_SENSOR=principal build
idf.py -DPRUEBA_SENSOR=principal -p /dev/ttyUSB0 flash monitor
```

Cada VL53L0X se prueba solo en su dirección inicial `0x29`; mantén apagado/desconectado el otro ToF durante esa prueba. La GY-85 debe conectarse con SDA a GPIO25, SCL a GPIO22 y GND común. Alimenta el pin `3.3V` de la placa desde 3V3 del ESP32 y deja `VCC_IN` sin conectar.
