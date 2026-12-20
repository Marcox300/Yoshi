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
# Mundo normal, sin obstáculo (opción por defecto):
ros2 launch scaler_bringup simulation.launch.py world:=stairs

# Escalera con un obstáculo centrado directamente delante del robot:
ros2 launch scaler_bringup simulation.launch.py world:=stairs_tube

# Mundo vacío (suelo plano para pruebas de locomoción y salto libre):
ros2 launch scaler_bringup simulation.launch.py world:=empty

# Mundo con obstáculo lateral frente al ToF izquierdo (prueba AVOID + ALIGN + Salto):
ros2 launch scaler_bringup simulation.launch.py world:=stairs_obstacle

# Mundo de escaleras con obstáculo cilíndrico (prueba de detección y evasión):
ros2 launch scaler_bringup simulation.launch.py world:=stairs_tube

# Sin interfaz gráfica de Gazebo (headless) o sin RViz2:
ros2 launch scaler_bringup simulation.launch.py gui:=false rviz:=false
```

### Prueba automática (simulación + controlador)

Para lanzar Gazebo y la prueba en una sola terminal, ejecuta:

```bash
ros2 launch scaler_bringup demo_test.launch.py
```

Por defecto usa `stairs`, sin obstáculo. Estas son las dos opciones principales para comparar la prueba:

```bash
# Sin obstáculo
ros2 launch scaler_bringup demo_test.launch.py world:=stairs

# Obstáculo centrado directamente delante del robot
ros2 launch scaler_bringup demo_test.launch.py world:=stairs_tube

# Variante lateral: obstáculo delante solo del ToF izquierdo
ros2 launch scaler_bringup demo_test.launch.py world:=stairs_obstacle
```

También puedes desactivar las interfaces gráficas:

```bash
ros2 launch scaler_bringup demo_test.launch.py gui:=false rviz:=false
```

Este launch inicia `simulation.launch.py` en modo `sim` y `scaler_test_jump`, que espera a que la misión esté lista, envía el botón virtual y muestra la telemetría hasta `DONE` o `ERROR`.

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

# 5. Ver articulaciones y posición de los encoders (crank_l_slot/r_slot: 0..19):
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
| `/scaler/joint_states` | `sensor_msgs/msg/JointState` | Reliable | ~12.5 Hz (`crank_l`, `crank_r`, `carriage`, `latch_servo`, `crank_l_slot`, `crank_r_slot`) |
| `/scaler/odom` | `nav_msgs/msg/Odometry` | Reliable | 10 Hz (`odom` → `base_link`) |
| `/scaler/mission/state` | `std_msgs/msg/Int8` | Reliable | 2 Hz (`0 INIT`, `1 IDLE`, `2 APPROACH`, `3 AVOID`, `4 ALIGN`, `5 PARK`, `6 ARM`, `7 FIRE`, `8 FLIGHT`, `9 LAND_CHECK`, `10 REWIND`, `11 DONE`, `12 ERROR`) |
| `/scaler/jump/state` | `std_msgs/msg/Int8` | Reliable | 2 Hz (`0 UNKNOWN`, `1 LOADING`, `2 SLACKING`, `3 READY`, `4 FIRING`, `5 AIRBORNE`, `6 FAULT`) |

### Pruebas de robustez de los sensores ToF

El nodo `scaler_sim_node` permite introducir errores sistemáticos independientes en los dos sensores VL53L0X para reproducir posibles desviaciones de calibración del hardware real.

Se utilizan cuatro parámetros ROS 2:

| Parámetro | Valor por defecto | Función |
|---|---:|---|
| `tof_bias_left_mm` | `0.0` | Sesgo artificial del ToF izquierdo (mm). |
| `tof_bias_right_mm` | `0.0` | Sesgo artificial del ToF derecho (mm). |
| `tof_cal_left_mm` | `0.0` | Compensación de calibración del ToF izquierdo (mm). |
| `tof_cal_right_mm` | `0.0` | Compensación de calibración del ToF derecho (mm). |

La lectura corregida que utiliza la misión es:

```text
distancia_corregida = distancia_medida + bias - calibracion
```

La corrección se aplica únicamente a lecturas válidas y antes del filtrado.

También se puede añadir ruido gaussiano independiente a cada sensor en la simulación. La desviación estándar se configura en milímetros; el ruido se toma una vez por lectura Gazebo (10 Hz), antes del filtro de la misión. Una semilla fija reproduce la misma secuencia para facilitar comparaciones. Las lecturas ruidosas se limitan al rango físico del sensor (mínimo configurado en el scan y máximo 1200 mm). Estos parámetros solo los consume `scaler_sim_node` en los modos `sim` y `auto`; el modo `twin` no se modifica.

| Parámetro | Valor por defecto | Función |
|---|---:|---|
| `tof_noise_left_stddev_mm` | `0.0` | Desviación estándar del ruido gaussiano del ToF izquierdo (mm). |
| `tof_noise_right_stddev_mm` | `0.0` | Desviación estándar del ruido gaussiano del ToF derecho (mm). |
| `tof_noise_seed` | `1` | Semilla para repetir la secuencia de ruido. El sensor derecho utiliza una secuencia independiente. |

Para probar ruido de 10 mm RMS en ambos sensores junto con los sesgos observados en el robot real (+10 mm izquierdo y −10 mm derecho):

```bash
ros2 launch scaler_bringup demo_test.launch.py \
  tof_bias_left_mm:=10.0 tof_bias_right_mm:=-10.0 \
  tof_noise_left_stddev_mm:=10.0 tof_noise_right_stddev_mm:=10.0 \
  tof_noise_seed:=42
```

Cambia `tof_noise_seed` para repetir la prueba con otra realización aleatoria. Mantén la semilla fija al comparar resultados. Ajusta la desviación estándar si tienes mediciones del ruido real; 10 mm es solo un valor inicial de prueba, no una caracterización del VL53L0X.

#### Escenario 1 — Referencia sin desfase

Arrancar el nodo con los parámetros por defecto:

```bash
ros2 run scaler_twin scaler_sim_node --ros-args -p use_sim_time:=true
```

Ejecutar la prueba automática y registrar:
- Lecturas de ambos ToF.
- Yaw del robot al llegar a PARK.
- Resultado de la fase ALIGN.
- Resultado de la comprobación de pared plana durante SCAN.

Este escenario sirve como referencia.

#### Escenario 2 — Introducir un desfase de ±10 mm

Simular un sensor que mide 10 mm de más y otro que mide 10 mm de menos:

```bash
ros2 run scaler_twin scaler_sim_node --ros-args -p use_sim_time:=true \
  -p tof_bias_left_mm:=10.0 \
  -p tof_bias_right_mm:=-10.0
```

Ejecutar la misma prueba automática.

**Resultado esperado:**
- Los sensores presentan una diferencia artificial de 20 mm entre sus errores.
- La fase ALIGN puede terminar con una orientación incorrecta.
- El robot puede presentar un yaw residual respecto al escenario de referencia.
- La comprobación de pared plana durante SCAN puede producir falsos negativos.

Registrar el yaw final en PARK y compararlo con el escenario 1.

#### Escenario 3 — Compensar el desfase mediante calibración

Mantener los sesgos artificiales y aplicar una compensación de igual magnitud:

```bash
ros2 run scaler_twin scaler_sim_node --ros-args -p use_sim_time:=true \
  -p tof_bias_left_mm:=10.0 \
  -p tof_bias_right_mm:=-10.0 \
  -p tof_cal_left_mm:=10.0 \
  -p tof_cal_right_mm:=-10.0
```

**Resultado esperado:**
- Las lecturas corregidas coinciden con las del escenario sin desfase.
- La fase ALIGN recupera su comportamiento de referencia.
- La comprobación de pared plana vuelve a funcionar correctamente.
- El yaw final en PARK debe aproximarse al obtenido en el escenario 1.

#### Escenario 4 — Ruido aleatorio con sesgo compensado

Mantener los sesgos de +10 mm y −10 mm y compensarlos, añadiendo ruido de 10 mm RMS a cada ToF:

```bash
ros2 launch scaler_bringup demo_test.launch.py \
  tof_bias_left_mm:=10.0 tof_bias_right_mm:=-10.0 \
  tof_cal_left_mm:=10.0 tof_cal_right_mm:=-10.0 \
  tof_noise_left_stddev_mm:=10.0 tof_noise_right_stddev_mm:=10.0 \
  tof_noise_seed:=42
```

Repite primero con la misma semilla para confirmar que la ejecución es reproducible. Después cambia solo `tof_noise_seed` y repite varias veces: las diferencias entre resultados muestran la sensibilidad de ALIGN, SCAN y el yaw final a distintas realizaciones del ruido. Compara contra el escenario 3, que usa la misma compensación y no añade ruido. Si conoces la desviación estándar medida en el robot real, úsala en lugar de 10 mm.

#### Tabla de resultados

| Escenario | Bias izquierdo | Bias derecho | Calibración izquierda | Calibración derecha | Ruido RMS (izq./der.) |
|---|---:|---:|---:|---:|---:|
| Referencia | 0 mm | 0 mm | 0 mm | 0 mm | 0 / 0 mm |
| Desfase ±10 mm | +10 mm | -10 mm | 0 mm | 0 mm | 0 / 0 mm |
| Compensado | +10 mm | -10 mm | +10 mm | -10 mm | 0 / 0 mm |
| Compensado con ruido | +10 mm | -10 mm | +10 mm | -10 mm | 10 / 10 mm |

**Criterio de comparación:** el escenario compensado sin ruido debe reproducir aproximadamente las lecturas, el comportamiento de ALIGN y el yaw final de la referencia. Con ruido, registra la variación entre semillas y comprueba si la misión completa cada fase de forma consistente.

La comparación debe realizarse con el mismo mundo, condiciones iniciales y secuencia de prueba.

**Importante:** esta prueba valida la compensación de errores sistemáticos de los ToF en la simulación. No sustituye una calibración física de los sensores VL53L0X.
