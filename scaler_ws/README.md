# scaler_ws — Simulación Gazebo Harmonic y Gemelo Digital de Scaler (ROS 2 Jazzy)

Workspace de **ROS 2 Jazzy + Gazebo Harmonic** (`gz_ros2_control` + `ros_gz_bridge`) para el robot **Scaler** (hexápodo saltarín con ESP32 y micro-ROS).

Permite lanzar **por un lado la simulación** en Gazebo + RViz2 (`simulation.launch.py`) y **en paralelo, en otra terminal**, lanzar bien **la prueba** (`demo_test.launch.py` / `scaler_test_jump` / `scaler_cli`) o bien **la ESP32 real** con [`scaler_firmware`](../robotica/scaler_esp32_microros/scaler_firmware) (`micro_ros_agent`):
1. **Con la prueba o CLI en paralelo (sin ESP32 conectada)**: Gazebo simula el contacto de las patas hexápodas, el salto balístico con las gomas de látex, la IMU y los 2 sensores ToF VL53L0X, publicando exactamente los mismos 7 topics `/scaler/*` que la ESP32.
2. **Con la ESP32 real en paralelo (`mode:=auto` por defecto, o `mode:=twin`)**: Detecta automáticamente los topics `/scaler/*` publicados por la ESP32 a través del `micro_ros_agent`, silencia la telemetría simulada para no interferir y replica en tiempo real sus articulaciones, cinemática cerrada de 6 barras y salto en Gazebo y RViz2.

---

## 1. Estructura de paquetes (`src/`)

- [`scaler_description`](src/scaler_description/README.md): Modelo URDF/xacro (`robots/scaler.urdf.xacro`), las 42 mallas STL exportadas de `jordan.FCStd`, masas e inercias reales del CAD (`~1.00 kg`), sensores Gazebo (`imu_link`, `tof_left_link`, `tof_right_link`), configuración de controladores `ros2_control` y vista RViz2.
- [`scaler_bringup`](src/scaler_bringup/README.md): Launch files de simulación y gemelo digital, configuración de `ros_gz_bridge` y mundos de Gazebo (`stairs.sdf`, `stairs_obstacle.sdf`, `stairs_tube.sdf`, `empty.sdf`).
- [`scaler_twin`](src/scaler_twin/README.md): Nodos en C++ (`rclcpp`):
  - `scaler_sim_node`: física del salto (gomas de látex + cabrestante + servo SG90), cinemática analítica del hexápodo, misión autónoma del firmware y publicación de `/scaler/*`.
  - `scaler_twin_mirror`: nodo espejo para el robot real (solo se suscribe a `/scaler/*`).
  - `scaler_cli`: consola interactiva para lanzar la misión, mover el robot, saltar y ver telemetría.
  - `scaler_test_jump`: nodo de prueba automática que avanza durante **2 segundos** (`/cmd_vel`), se detiene/aparca patas, ejecuta el **salto** y muestra por pantalla en tiempo real las lecturas simuladas de la **IMU** y de los **2 sensores ToF**.

---

## 2. Requisitos y compilación

Requisitos instalados en Ubuntu 24.04 + ROS 2 Jazzy:
```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard
```

Para compilar el workspace:
```bash
cd /home/luis/Desktop/uni/curso_4/cuatri_1/mecatronica/scaler/scaler_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

> **Importante:** En **cada terminal nueva** que abras para lanzar comandos, carga siempre el entorno primero:
> ```bash
> cd scaler/scaler_ws
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```

---

## 3. Cómo lanzar en paralelo (Simulación + Prueba o ESP32)

### Paso 1 (Terminal 1) — Lanzar únicamente la simulación (Gazebo + RViz2 + Controladores)

Abre una terminal para dejar corriendo el entorno de simulación (sin arrancar ninguna prueba automática):

```bash
# Mundo por defecto: escalera del Lab III (peldaño de 181 mm)
ros2 launch scaler_bringup simulation.launch.py
```

Variantes útiles con argumentos:
```bash
# Mundo vacío (suelo plano para pruebas de locomoción y salto libre):
ros2 launch scaler_bringup simulation.launch.py world:=empty

# Mundo con obstáculo lateral frente al ToF izquierdo (prueba AVOID + ALIGN + Salto):
ros2 launch scaler_bringup simulation.launch.py world:=stairs_obstacle

# Mundo de escaleras con obstáculo cilíndrico (prueba de detección y evasión):
ros2 launch scaler_bringup simulation.launch.py world:=stairs_tube

# Sin interfaz gráfica de Gazebo (headless) o sin RViz2:
ros2 launch scaler_bringup simulation.launch.py gui:=false rviz:=false
```

### Paso 2 (Terminal 2, en paralelo) — Lanzar la prueba, la ESP32 o la CLI

Con `simulation.launch.py` ya abierto en la Terminal 1, elige qué lanzar en paralelo en una 2ª terminal:

**Opción 1 — Lanzar la prueba automática en paralelo (2 s avance → parada → salto + impresión IMU y ToF):**
```bash
ros2 launch scaler_bringup demo_test.launch.py
# (equivalente a: ros2 run scaler_twin scaler_test_jump)
```
*(No vuelve a abrir Gazebo: se conecta a la simulación activa, recarga el cabrestante si hace falta, avanza 2 s, aparca patas, salta, imprime IMU/ToF y termina).*

**Opción 2 — Conectar la ESP32 real en paralelo (`micro_ros_agent`):**
```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```
*(Al encender la ESP32 con `scaler_firmware`, `scaler_sim_node` detecta automáticamente sus publicaciones en `/scaler/*`, silencia los sensores simulados y mueve el gemelo digital en Gazebo y RViz2 en tiempo real).*

**Opción 3 — Consola interactiva `scaler_cli`:**
```bash
ros2 run scaler_twin scaler_cli
```
Comandos disponibles dentro de `scaler>`:
- `start` (o `button`): simula pulsar el botón físico `GPIO 23` de la ESP32 (inicia/para/reinicia la misión autónoma `APPROACH → ALIGN → PARK → ARM → FIRE → FLIGHT → LAND_CHECK → REWIND → DONE`).
- `walk <v> <w>`: caminar o girar manualmente con valores en `[-1.0 .. 1.0]` (ej. `walk 0.8 0.0` avanza recto, `walk 0.0 0.6` gira a la izquierda).
- `stop`: detiene los motores N20 de las patas.
- `park`: aparca las manivelas en posición de salto (`0 rad`, patas recogidas sobre los patines).
- `fire`: acciona el servo SG90 (`+35°`), libera el gancho y dispara el salto.
- `load`: activa el cabrestante para volver a tensar y enganchar el carro en `0.0 m`.
- `status`: muestra en pantalla toda la telemetría actual de `/scaler/*` (funciona tanto con simulación como con la ESP32 real).
- `help` / quit.

**Opción 4 — Teleoperación con teclado estándar (`cmd_vel`) o comandos por topic:**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# O comandos puntuales:
ros2 topic pub --once /scaler/sim/cmd std_msgs/msg/String "{data: 'button'}"
ros2 topic pub --once /scaler/sim/cmd std_msgs/msg/String "{data: 'park'}"
ros2 topic pub --once /scaler/sim/cmd std_msgs/msg/String "{data: 'fire'}"
ros2 topic pub --once /scaler/sim/cmd std_msgs/msg/String "{data: 'load'}"
```

---

### Caso B — Lanzar la simulación por componentes separados (estilo modular en varias terminales)

Si prefieres lanzar Gazebo, los controladores y el nodo del firmware en terminales independientes para depurar cada parte:

- **Terminal 1 (Gazebo + `robot_state_publisher` + `ros_gz_bridge`):**
  ```bash
  ros2 launch scaler_bringup robot_gazebo.launch.py world:=stairs rviz:=true
  ```
- **Terminal 2 (Spawners de `ros2_control`):**
  ```bash
  ros2 launch scaler_bringup robot_controllers.launch.py
  ```
- **Terminal 3 (Nodo de física de salto + firmware virtual `/scaler/*`):**
  ```bash
  ros2 run scaler_twin scaler_sim_node --ros-args -p use_sim_time:=true
  ```
- **Terminal 4 (CLI de control):**
  ```bash
  ros2 run scaler_twin scaler_cli
  ```

---

### Caso C — Gemelo Digital conectado a la ESP32 real (`mode:=twin`)

Cuando la ESP32 física está encendida ejecutando `scaler_firmware` y conectada por WiFi al agente micro-ROS:

- **Terminal 1 (Agente micro-ROS en el puerto UDP 8888, o el que tengas configurado en `menuconfig`):**
  ```bash
  ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
  ```
- **Terminal 2 (Gemelo Digital en Gazebo Harmonic + RViz2):**
  ```bash
  ros2 launch scaler_bringup digital_twin.launch.py
  # Opciones: world:=stairs | world:=empty | gui:=true | rviz:=true
  ```
  *(En este modo se lanza `scaler_twin_mirror`, que **no publica** nada en `/scaler/*` para no interferir con la ESP32: únicamente se suscribe a `/scaler/joint_states`, `/scaler/odom`, `/scaler/imu/data`, `/scaler/mission/state` y `/scaler/jump/state`, resuelve la cinemática de 6 barras de las patas y mueve el modelo 3D en tiempo real).*

- **Terminal 3 (Opcional — Monitorizar telemetría de la ESP32 real):**
  ```bash
  ros2 run scaler_twin scaler_cli
  # Escribe "status" para inspeccionar todos los sensores y estados en vivo
  ```

---

### Caso D — Solo visualización del modelo URDF en RViz2 (sin Gazebo)

Para inspeccionar únicamente las mallas, ejes TF y articulaciones con sliders (`joint_state_publisher_gui`):
```bash
ros2 launch scaler_description robot_state_publisher.launch.py
```

---

## 4. Comandos de verificación e inspección

Con la simulación o el gemelo digital en marcha:

```bash
# 1. Comprobar que los 3 controladores de ros2_control están activos:
ros2 control list_controllers

# 2. Listar los topics del firmware (/scaler/*):
ros2 topic list | grep ^/scaler

# 3. Ver lecturas de los sensores ToF (QoS Best Effort, igual que en RosBridge.cpp):
ros2 topic echo /scaler/range/left --qos-reliability best_effort
ros2 topic echo /scaler/range/right --qos-reliability best_effort

# 4. Ver lecturas de la IMU MPU-6050 (50 Hz, Best Effort):
ros2 topic echo /scaler/imu/data --qos-reliability best_effort

# 5. Ver articulaciones del firmware (crank_l, crank_r, carriage, latch_servo):
ros2 topic echo /scaler/joint_states

# 6. Ver odometría y estados de misión / salto:
ros2 topic echo /scaler/odom
ros2 topic echo /scaler/mission/state
ros2 topic echo /scaler/jump/state

# 7. Validar el URDF/xacro manualmente:
xacro $(ros2 pkg prefix scaler_description)/share/scaler_description/robots/scaler.urdf.xacro hardware:=gazebo > /tmp/scaler.urdf
check_urdf /tmp/scaler.urdf
```

---

## 5. Referencia de topics y estados de `scaler_firmware`

| Topic | Tipo | QoS | Frecuencia / Frame |
|---|---|---|---|
| `/scaler/imu/data` | `sensor_msgs/msg/Imu` | Best Effort | 50 Hz (`frame_id: imu_link`) |
| `/scaler/range/left` | `sensor_msgs/msg/Range` | Best Effort | 10 Hz (`frame_id: tof_left_link`, INFRARED, 0.03–1.20 m) |
| `/scaler/range/right` | `sensor_msgs/msg/Range` | Best Effort | 10 Hz (`frame_id: tof_right_link`, INFRARED, 0.03–1.20 m) |
| `/scaler/joint_states` | `sensor_msgs/msg/JointState` | Reliable | ~12.5 Hz (`crank_l`, `crank_r`, `carriage`, `latch_servo`) |
| `/scaler/odom` | `nav_msgs/msg/Odometry` | Reliable | 10 Hz (`odom` → `base_link`) |
| `/scaler/mission/state` | `std_msgs/msg/Int8` | Reliable | 2 Hz (`0 INIT`, `1 IDLE`, `2 APPROACH`, `3 AVOID`, `4 ALIGN`, `5 PARK`, `6 ARM`, `7 FIRE`, `8 FLIGHT`, `9 LAND_CHECK`, `10 REWIND`, `11 DONE`, `12 ERROR`) |
| `/scaler/jump/state` | `std_msgs/msg/Int8` | Reliable | 2 Hz (`0 UNKNOWN`, `1 LOADING`, `2 SLACKING`, `3 READY`, `4 FIRING`, `5 AIRBORNE`, `6 FAULT`) |