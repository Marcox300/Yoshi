# scaler_twin

Nodos C++ (`rclcpp`) del gemelo digital y simulación del firmware micro-ROS de **Scaler** (`robotica/scaler_esp32_microros/scaler_firmware`).

## Nodos

| Ejecutable | Modo | Función |
|---|---|---|
| `scaler_sim_node` | `mode:=auto` (por defecto) o `mode:=sim` | Simula en Gazebo la cinemática de 6 barras del hexápodo, la física neo-Hookeana de las gomas de látex + cabrestante + servo SG90 del salto y publica los 7 topics `/scaler/*`. Con `auto_esp32_mirror:=true` (`mode:=auto`), si detecta una ESP32 real publicando `/scaler/*` en paralelo, silencia su telemetría simulada y pasa automáticamente a replicar en vivo a la ESP32. |
| `scaler_twin_mirror` | `mode:=twin` (solo espejo) | **Solo se suscribe** a los topics `/scaler/*` publicados por micro-ROS desde la ESP32 real (`joint_states`, `odom`, `imu/data`, `mission/state`, `jump/state`), resuelve analíticamente los lazos de 6 barras de las patas y replica la postura 3D y el salto del robot real en Gazebo y RViz2. |
| `scaler_cli` | Ambos | Terminal interactiva (`start`, `walk <v> <w>`, `stop`, `park`, `load`, `fire`, `status`) para monitorizar `/scaler/*` y controlar la simulación. |
| `scaler_test_jump` | En paralelo con `simulation.launch.py` | Nodo de prueba independiente (`ros2 launch scaler_bringup demo_test.launch.py` o `ros2 run scaler_twin scaler_test_jump`): espera a la simulación activa, recarga si es necesario, avanza (`/cmd_vel`) durante 2.0 s, para/aparca, dispara el salto e imprime en tiempo real la IMU y los 2 sensores ToF (`mm`). |

## Topics de `scaler_firmware` (`/scaler/*`)

| Topic | Tipo | QoS | Frame / Contenido |
|---|---|---|---|
| `/scaler/imu/data` | `sensor_msgs/msg/Imu` | Best Effort | `imu_link` (50 Hz) |
| `/scaler/range/left` | `sensor_msgs/msg/Range` | Best Effort | `tof_left_link`, INFRARED, FOV 0.44 rad, 0.03–1.20 m (10 Hz) |
| `/scaler/range/right` | `sensor_msgs/msg/Range` | Best Effort | `tof_right_link`, INFRARED, FOV 0.44 rad, 0.03–1.20 m (10 Hz) |
| `/scaler/joint_states` | `sensor_msgs/msg/JointState` | Reliable | `[crank_l, crank_r, carriage, latch_servo]` (~12.5 Hz) |
| `/scaler/odom` | `nav_msgs/msg/Odometry` | Reliable | `odom` → `base_link` (10 Hz) |
| `/scaler/mission/state` | `std_msgs/msg/Int8` | Reliable | `0 INIT .. 12 ERROR` (2 Hz) |
| `/scaler/jump/state` | `std_msgs/msg/Int8` | Reliable | `0 UNKNOWN .. 6 FAULT` (2 Hz) |
