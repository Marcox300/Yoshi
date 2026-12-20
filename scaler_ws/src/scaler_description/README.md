# scaler_description

Modelo URDF/xacro, mallas STL exportadas de `jordan.FCStd`, sensores de Gazebo Harmonic y configuración de `ros2_control` del robot **Scaler** (hexápodo saltarín con micro-ROS en ESP32).

## Archivos

| Ruta | Contenido |
|---|---|
| `robots/scaler.urdf.xacro` | **Entry point.** Incluye cinemática, `ros2_control` y sensores Gazebo (`hardware:=mock\|gazebo`). |
| `urdf/scaler.xacro` | Cinemática, inercias de CAD (`~1.00 kg`), lanzador a 25°, patas hexápodas de 6 barras y frames de sensores. |
| `urdf/scaler.ros2_control.xacro` | Sistema `ros2_control` (`GazeboSimSystem` / `GenericSystem`). |
| `urdf/sensors.xacro` | IMU MPU-6050 (`imu_link`), 2 sensores ToF VL53L0X (`tof_left_link`, `tof_right_link`), odometría y fricciones. |
| `config/scaler_controllers.yaml` | `joint_state_broadcaster`, `mechanism_position_controller` y `carriage_effort_controller`. |
| `meshes/stl/` | 42 mallas STL en metros exportadas desde `jordan.FCStd`. |
| `rviz/scaler.rviz` | Configuración RViz2 con modelo 3D, TF, conos `Range` (`/scaler/range/*`) y `/scaler/odom`. |

## Frames y Joints compatibles con `scaler_firmware`

- **Frames TF:** `odom` → `base_link`, `imu_link`, `tof_left_link`, `tof_right_link`.
- **Joints principales (`/scaler/joint_states`):** `crank_l` y `crank_r` (rad, incrementos firmados de encoder de 20 huecos/vuelta), `carriage` (m, `0.0` cargado → `0.081` disparado), `latch_servo` (rad, `0.0` reposo → `0.6109` disparo).
- **Posición modular de encoders:** `crank_l_slot` y `crank_r_slot` (índice entero `0..19`, envuelve al cruzar el cero; para diagnóstico, no es un joint físico del URDF). La simulación publica el ángulo de manivela cuantizado a esos 20 pasos/vuelta y también el índice modular.
- **Joints cinemáticos del mecanismo de 6 barras:** `mid_l/r`, `conn_l/r`, `rear_l/r`, `front_l/r`, `link_rear_l/r`, `link_front_l/r` y `hook_joint`.

## Uso standalone (RViz)

```bash
ros2 launch scaler_description robot_state_publisher.launch.py
```
