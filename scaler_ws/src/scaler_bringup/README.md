# scaler_bringup

Launch files, mundos de Gazebo Harmonic y configuración de `ros_gz_bridge` para la simulación física y el **Gemelo Digital** de **Scaler**.

## Launch files

| Launch | Qué lanza |
|---|---|
| `simulation.launch.py` | Entorno de simulación (sin prueba automática): Gazebo Harmonic + robot + controladores + RViz2 + nodo puente (`mode:=sim` por defecto: acepta la prueba/CLI en paralelo y pasa automáticamente a espejo Gemelo Digital si detecta la ESP32 en `/scaler/*`). |
| `demo_test.launch.py` | **Solo la prueba** (para lanzar en otra terminal en paralelo con `simulation.launch.py`): ejecuta `scaler_test_jump` (avanza 2 s, para, salta e imprime IMU y ToF en consola). |
| `digital_twin.launch.py` | Atajo de `simulation.launch.py mode:=twin` (modo exclusivamente espejo de la ESP32 real en `/scaler/*`). |
| `robot_gazebo.launch.py` | Servidor Gazebo (+ GUI), `robot_state_publisher` (`hardware:=gazebo`), spawn del modelo y `ros_gz_bridge`. |
| `robot_controllers.launch.py` | Spawners de `joint_state_broadcaster`, `mechanism_position_controller` y `carriage_effort_controller`. |

## Mundos (`worlds/`)

| Mundo | Contenido |
|---|---|
| `stairs` (por defecto) | Escalera del Lab III (`riser = 181 mm`, `tread = 298 mm`, `width = 1.95 m`) a 50 cm del origen, sin obstáculo añadido. |
| `stairs_tube` | Escalera del Lab III con un tubo centrado directamente delante del robot, para probar la detección frontal con ambos ToF. |
| `stairs_obstacle` | Escalera del Lab III con un obstáculo lateral frente solo al ToF izquierdo para probar `AVOID` + `ALIGN` + `FIRE`. |
| `empty` | Suelo plano e iluminación. |

Para seleccionar las dos opciones principales de la prueba automática:

```bash
# Sin obstáculo
ros2 launch scaler_bringup demo_test.launch.py world:=stairs

# Obstáculo centrado delante del robot
ros2 launch scaler_bringup demo_test.launch.py world:=stairs_tube
```

En `simulation.launch.py` se seleccionan con los mismos valores: `world:=stairs` o `world:=stairs_tube`.

## Uso rápido (en paralelo)

```bash
# Terminal 1 — Lanzar la simulación (Gazebo + RViz2 + controladores)
ros2 launch scaler_bringup simulation.launch.py

# Terminal 2 (Opción A) — Lanzar la prueba automática en paralelo
ros2 launch scaler_bringup demo_test.launch.py

# Terminal 2 (Opción B) — Conectar la ESP32 real en paralelo
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

# Terminal 2 (Opción C) — CLI interactiva
ros2 run scaler_twin scaler_cli
```
