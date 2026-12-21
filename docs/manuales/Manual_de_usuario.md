# Manual de usuario — yoshi

## 1. Descripción

yoshi es un robot hexápodo con un mecanismo de salto diseñado para aproximarse a una escalera, alinearse con el peldaño y superar un escalón mediante un lanzador elástico.

## 2. Componentes principales

- Dos motores N20 accionan las patas, uno por cada lado.
- Un motor JGA25-370 acciona el cabrestante del lanzador.
- Un servo SG90 libera el gancho.
- Dos sensores ToF miden la distancia frontal y una IMU mide la orientación y el movimiento.
- Una ESP32 ejecuta el firmware y publica telemetría mediante micro-ROS.

Consulta el [pinout y las conexiones](../../electronics/README.md) y la [descripción mecánica](../mechanical/README.md).

## 3. Manuales de montaje

- [Manual detallado de montaje de la estructura](<Montaje estructura detallado.pdf>)
- [Manual detallado de montaje de las patas](<Montaje patas detallado.pdf>)

## 4. Requisitos antes del uso

> **⚠️ ADVERTENCIA IMPORTANTE DE SEGURIDAD:** Para realizar la prueba, carga el mecanismo colocando la catapulta y sus dos barras justo antes del uso y con sumo cuidado. El firmware parte del supuesto de que el mecanismo está cargado. Mantén a las personas alejadas del robot y de la trayectoria de lanzamiento durante la carga y el uso. No manipules el mecanismo mientras haya tensión almacenada.

- Colocar el robot en una superficie estable y despejada, con espacio suficiente delante y alrededor.
- Revisar que patas, barras, ruedas de encoder, cabrestante, cordón, bandas elásticas y gancho estén montados y sin daños visibles.
- Confirmar que la batería y las conexiones de alimentación estén aseguradas.
- Mantener el interruptor principal apagado al conectar la ESP32 por USB.
- Comprobar que los sensores estén despejados y que el robot tenga una escalera o superficie de prueba adecuada delante.
- El firmware actual considera que el mecanismo de salto arranca cargado. El final de carrera está sin asignar; comprobar físicamente el estado del mecanismo antes de iniciar.

En este manual, **cargar la catapulta** significa colocar la catapulta y sus dos barras. Hazlo únicamente justo antes del uso y con sumo cuidado.

## 5. Encendido e inicio de la misión

1. Colocar el robot en la posición inicial definida para la prueba.
2. Encender la alimentación principal y esperar a que el firmware inicialice los sensores.
3. Confirmar que la misión llega al estado `IDLE` mediante la telemetría disponible.
4. Pulsar el botón BOOT de la ESP32 para iniciar la misión.
5. Dejar libre el recorrido mientras el robot se aproxima, detecta y alinea con el peldaño, aparca las patas y ejecuta el salto.

El comportamiento exacto puede depender de la versión cargada en la ESP32. Consulta la [configuración actual del firmware](../../robotica/yoshi_esp32_microros/yoshi_firmware/README.md).

## 6. Parada y fin de uso

- Durante la misión, el botón BOOT solicita la parada: el firmware detiene el movimiento y pasa al estado ERROR.
- El botón BOOT no corta la alimentación ni reinicia físicamente la ESP32. Para apagar el robot, utiliza el interruptor principal cuando sea seguro acercarse. Al volver a encender la alimentación, la ESP32 se reinicia.
- Al terminar, desconecta la alimentación antes de manipular motores, electrónica o el lanzador.
- Descarga de forma controlada la tensión almacenada en las bandas antes de guardar o desmontar el mecanismo.

## 7. Estados, indicadores y topics de ROS 2

El firmware publica el estado de la misión en `/yoshi/mission/state` y el estado del mecanismo de salto en `/yoshi/jump/state`. Ambos son mensajes `std_msgs/msg/Int8`, publicados aproximadamente a 2 Hz. Los valores corresponden a los estados enumerados abajo; `INIT` indica inicialización, `IDLE` que está listo, `DONE` que acabó la misión y `ERROR` que se detuvo por un fallo o una parada. Ante `ERROR`, consulta los logs y la causa antes de volver a iniciar.

| Topic | Tipo | Contenido |
|---|---|---|
| `/yoshi/mission/state` | `std_msgs/msg/Int8` | Misión: 0 `INIT`, 1 `IDLE`, 2 `APPROACH`, 3 `AVOID`, 4 `ALIGN`, 5 `PARK`, 6 `ARM`, 7 `FIRE`, 8 `FLIGHT`, 9 `LAND_CHECK`, 10 `REWIND`, 11 `DONE`, 12 `ERROR`, 13 `SCAN`, 14 `SIDESTEP`. |
| `/yoshi/jump/state` | `std_msgs/msg/Int8` | Mecanismo: 0 `UNKNOWN`, 1 `LOADING`, 2 `SLACKING`, 3 `READY`, 4 `FIRING`, 5 `AIRBORNE`, 6 `FAULT`. |
| `/yoshi/joint_states` | `sensor_msgs/msg/JointState` | Posiciones de manivelas, carro del lanzador y servo, además de índices de los encoders. |
| `/yoshi/odom` | `nav_msgs/msg/Odometry` | Estimación de la posición y orientación del robot. |
| `/yoshi/imu/data` | `sensor_msgs/msg/Imu` | Orientación, aceleración y velocidad angular de la IMU. |
| `/yoshi/range/left`, `/yoshi/range/right` | `sensor_msgs/msg/Range` | Distancias medidas por los sensores ToF izquierdo y derecho. |

El código acordado para los LED azul y rojo es:

| Estado | Azul | Rojo |
|---|---|---|
| `INIT`, `SCAN` | Un pulso lento | Apagado |
| `IDLE` | Fijo | Apagado |
| `APPROACH`, `AVOID`, `ALIGN`, `SIDESTEP` | Parpadeo lento | Apagado |
| `PARK`, `ARM`, `REWIND` | Dos destellos, con pausa | Apagado |
| `FIRE`, `FLIGHT`, `LAND_CHECK` | Fijo | Parpadeo rápido |
| `DONE` | Dos destellos y pausa | Apagado |
| `ERROR` | Apagado | Tres destellos rápidos y pausa |

Los LED dan una indicación resumida. Para conocer el estado exacto, consulta los topics de misión y salto y los logs del firmware. El patrón deberá estar implementado en el firmware para que los indicadores físicos lo reflejen.

## 8. Gemelo digital

El gemelo digital representa en Gazebo y RViz2 el movimiento y la postura del robot real. En modo espejo recibe la telemetría de la ESP32 mediante micro-ROS y los topics `/yoshi/*`: las articulaciones y encoders mueven el modelo, mientras que la odometría y la IMU actualizan su pose y orientación. Los estados de misión y salto se reciben para mostrar en qué fase se encuentra el robot. Este modo es de visualización y supervisión: no envía órdenes al robot físico ni sustituye las comprobaciones reales.

Conecta la ESP32 y, en una terminal con ROS 2 Jazzy, inicia el agente micro-ROS:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

Con el workspace de ROS 2 compilado, abre otra terminal, carga el entorno del workspace y ejecuta:

```bash
cd simulation/yoshi_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch yoshi_bringup simulation.launch.py mode:=twin
```

El launch abre Gazebo y RViz2 en modo espejo. La ESP32 debe estar encendida y publicando sus topics. Para ver los tipos, valores y frecuencias con más detalle, consulta el [README del gemelo digital](../../simulation/yoshi_ws/src/yoshi_twin/README.md) y el [README del workspace ROS 2](../../simulation/yoshi_ws/README.md).

## 9. Teleoperación para pruebas de electrónica

La carpeta [prueba_electronica](../../electronics/prueba_electronica/README.md) incluye un firmware de pruebas y el programa de control remoto [pc_control_motores.py](../../electronics/prueba_electronica/pc_control_motores.py). Este modo permite comprobar los motores, el servo y la telemetría de los sensores desde el teclado por ROS 2. Es una prueba directa de actuadores; no ejecuta la máquina de misión autónoma del firmware principal.

1. Carga en la ESP32 el firmware de pruebas `principal` siguiendo el README de electrónica y conéctala a la red configurada para micro-ROS.
2. En una terminal con ROS 2 Jazzy, inicia el agente:

   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
   ```

3. En otra terminal, desde la raíz del repositorio, ejecuta el control:

   ```bash
   source /opt/ros/jazzy/setup.bash
   python3 electronics/prueba_electronica/pc_control_motores.py
   ```

Las flechas o `WASD` mueven los dos motores N20; `U` y `J` recogen o sueltan el cabrestante; las teclas indicadas en pantalla controlan el servo. `Espacio` detiene los motores y `Q` sale del programa. La aplicación muestra la telemetría de `/motores/telemetria` y los mensajes de `/prueba/log`; publica órdenes en `/cmd_vel` y `/prueba/cmd`. Si se interrumpe la comunicación, un watchdog detiene los motores de corriente continua al dejar de recibir `/cmd_vel`.

Para estas pruebas, inmoviliza o eleva el chasis y mantén descargado el mecanismo de salto. Asegúrate de que nadie esté cerca de las patas, el cabrestante o la trayectoria del lanzador antes de accionar los motores.

## 10. Limitaciones conocidas

- La carga posterior al salto se estima por tiempo; el final de carrera no está conectado en la configuración actual.
- La distancia de avance lateral, los tiempos del cabrestante y otros parámetros requieren calibración en el robot real.
- La simulación y el gemelo digital sirven de apoyo, pero no sustituyen las comprobaciones físicas.

## 11. Datos por completar

- Versión de firmware y fecha de esta revisión.
- Procedimiento validado de encendido, inicio, parada y apagado.
- Alcance y límites de la superficie de prueba.
- Validar en el robot físico el significado final de los LED y el procedimiento de operación.
- Fotografías o diagramas de puesta en marcha.
