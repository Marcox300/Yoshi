# scaler_bringup

Launch files, mundos de Gazebo Harmonic y configuración de `ros_gz_bridge` para la simulación física y el **Gemelo Digital** de **Scaler**.

## Launch files

| Launch | Qué lanza |
|---|---|
| `simulation.launch.py` | Todo: Gazebo Harmonic + robot + controladores + RViz2 + nodo de simulación (`mode:=sim`) o espejo del robot real (`mode:=twin`). |
| `demo_test.launch.py` | Prueba automática: lanza Gazebo + RViz2 + `scaler_test_jump` (avanza 2 s, para, salta e imprime IMU y ToF en consola). |
| `digital_twin.launch.py` | Atajo directo de `simulation.launch.py mode:=twin` para conectarse en vivo al agente micro-ROS de la ESP32 real (`/scaler/*`). |
| `robot_gazebo.launch.py` | Servidor Gazebo (+ GUI), `robot_state_publisher` (`hardware:=gazebo`), spawn del modelo y `ros_gz_bridge`. |
| `robot_controllers.launch.py` | Spawners de `joint_state_broadcaster`, `mechanism_position_controller` y `carriage_effort_controller`. |

## Mundos (`worlds/`)

| Mundo | Contenido |
|---|---|
| `stairs` (por defecto) | Escalera del Lab III (`riser = 181 mm`, `tread = 298 mm`, `width = 1.95 m`) a 50 cm del origen. |
| `stairs_obstacle` | Escalera del Lab III con un obstáculo lateral frente al ToF izquierdo para probar `AVOID` + `ALIGN` + `FIRE`. |
| `empty` | Suelo plano e iluminación. |

## Uso rápido

```bash
# 1. Simulación física completa (Gazebo + RViz2 + topics /scaler/*)
ros2 launch scaler_bringup simulation.launch.py

# 2. En otra terminal: CLI interactiva para lanzar misión autónoma, caminar o saltar
ros2 run scaler_twin scaler_cli
#   scaler> start          # pulsa el botón virtual GPIO23 (misión autónoma completa)
#   scaler> walk 0.8 0.0   # caminar manual
#   scaler> park           # aparcar patas
#   scaler> fire           # disparar salto
#   scaler> load           # recargar cabrestante
#   scaler> status         # ver telemetría /scaler/*

# 3. Modo Gemelo Digital conectado a la ESP32 real con micro-ROS
ros2 launch scaler_bringup digital_twin.launch.py
```
