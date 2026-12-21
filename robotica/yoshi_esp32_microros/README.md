# ESP32 con micro-ROS y ROS 2 Jazzy

> Esta carpeta no es un workspace de ROS 2 (lleva `COLCON_IGNORE`): el firmware se compila con `idf.py`
> (ver `yoshi_firmware/README.md`) y la simulacion en PC con `make` (`firmware_sim/`). La simulacion de
> Gazebo es `simulation/yoshi_ws`, que es donde va `colcon build`.

Este proyecto permite conectar una placa ESP32 con ROS 2 Jazzy mediante micro-ROS sobre Wi-Fi y UDP.

Se utiliza el ejemplo `int32_sub_pub` del componente oficial `micro_ros_espidf_component` de Espressif.

## 1. Referencias

- [Tutorial oficial de Espressif: Introducing the micro-ROS component for ESP-IDF](https://developer.espressif.com/blog/2026/11/introducing-micro-ros-component/)
- [Repositorio oficial ESP-IDF](https://github.com/espressif/esp-idf)
- [Componente micro-ROS para ESP-IDF](https://github.com/micro-ROS/micro_ros_espidf_component)
- [Documentación ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)

## 2. Requisitos

- Ubuntu.
- Git.
- ROS 2 Jazzy.
- Docker Engine.
- ESP-IDF 5.5.
- Placa ESP32 clásica.
- Red Wi-Fi de 2,4 GHz.

## 3. Descargar el proyecto

Clonar el repositorio:

```bash
git clone https://github.com/USUARIO/yoshi.git
```

Entrar en el directorio del proyecto:

```bash
cd yoshi/robotica/yoshi_esp32_microros
```

## 4. Instalar ESP-IDF 5.5

Crear el directorio de instalación:

```bash
mkdir -p ~/esp
cd ~/esp
```

Clonar ESP-IDF:

```bash
git clone -b release/v5.5 --recursive \
  https://github.com/espressif/esp-idf.git
```

Entrar en el directorio e instalar las herramientas:

```bash
cd ~/esp/esp-idf
./install.sh
```

Activar el entorno:

```bash
. ./export.sh
```

Comprobar la instalación:

```bash
idf.py --version
```

Instalar las dependencias Python necesarias:

```bash
python -m pip install catkin_pkg colcon-common-extensions lark
```

## 5. Configurar el proyecto

Activar ESP-IDF:

```bash
. ~/esp/esp-idf/export.sh
```

Entrar en el directorio del ejemplo:

```bash
cd ~/yoshi/robotica/yoshi_esp32_microros/int32_sub_pub
```

Seleccionar el objetivo ESP32:

```bash
idf.py set-target esp32
```

Abrir el menú de configuración:

```bash
idf.py menuconfig
```

Configurar los siguientes parámetros:

- Middleware: `micro-ROS over eProsima Micro XRCE-DDS`.
- Interfaz de red: `WLAN interface`.
- Wi-Fi SSID: nombre de la red Wi-Fi.
- Wi-Fi Password: contraseña de la red.
- micro-ROS Agent IP: dirección IP local del ordenador.
- micro-ROS Agent Port: `8888`.

Para consultar la IP local del ordenador:

```bash
hostname -I
```

El ESP32 y el ordenador deben estar conectados a la misma red local.

**Importante:** las credenciales Wi-Fi se guardan en `sdkconfig`. Este archivo no debe subirse al repositorio.

###  Configurar micro-ROS mediante menuconfig

Ejecutar:

```bash
idf.py menuconfig
```

En el menú principal aparecen diferentes apartados:

```text
Build type  --->
Bootloader config  --->
Security features  --->
Application manager  --->
Serial flasher config  --->
Partition Table  --->
micro-ROS example-app settings  --->
micro-ROS Settings  --->
Compiler options  --->
Component config  --->
```

Entrar en:

```text
micro-ROS Settings  --->
```

Dentro de este apartado, configurar las siguientes opciones:

- Middleware: `micro-ROS over eProsima Micro XRCE-DDS`.
- Network interface: `WLAN interface`.
- Wi-Fi SSID: nombre de la red Wi-Fi.
- Wi-Fi Password: contraseña de la red.
- Agent IP: dirección IP del ordenador donde se ejecuta Docker.
- Agent Port: `8888`.

Para obtener la dirección IP del ordenador que ejecuta el agente, abrir otra terminal y ejecutar:

```bash
hostname -I
```

**Importante:** utilizar la IP del ordenador que ejecuta el micro-ROS Agent, no necesariamente el ordenador donde se compila el ESP32.

Por ejemplo, si el agente se ejecuta en el ordenador de un compañero, se debe introducir la IP local de ese compañero.

No utilizar `127.0.0.1` ni la IP interna de Docker (`172.17.0.1`).

El ESP32 y el ordenador del agente deben poder comunicarse a través de la misma red local.

Una vez configurados los parámetros, guardar los cambios y salir de `menuconfig`.

## 6. Iniciar el micro-ROS Agent

En una terminal, ejecutar el agente mediante Docker:

```bash
docker run -it --rm --net=host \
  microros/micro-ros-agent:jazzy \
  udp4 --port 8888
```

Si la imagen no está descargada previamente, Docker la descargará automáticamente.

Dejar esta terminal abierta mientras se utiliza el ESP32.

## 7. Compilar y cargar el firmware

En otra terminal, activar ESP-IDF:

```bash
. ~/esp/esp-idf/export.sh
```

Entrar en el proyecto:

```bash
cd ~/yoshi/robotica/yoshi_esp32_microros/int32_sub_pub
```

Compilar:

```bash
idf.py build
```

Conectar el ESP32 mediante USB y cargar el firmware. Sustituir `/dev/ttyUSB0` por el puerto correspondiente:

```bash
idf.py -p /dev/ttyUSB0 flash
```

Para consultar los mensajes de depuración:

```bash
idf.py -p /dev/ttyUSB0 monitor
```

El ESP32 se conectará a la red Wi-Fi y comenzará a publicar mensajes.

## 8. Comprobar la comunicación con ROS 2

En una tercera terminal, activar ROS 2 Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
```

Consultar los topics disponibles:

```bash
ros2 topic list
```

Deben aparecer, entre otros:

```text
/int32_publisher
/int32_subscriber
```

Escuchar los mensajes publicados:

```bash
ros2 topic echo /int32_publisher
```

Si la comunicación funciona correctamente, aparecerán valores enteros consecutivos publicados por el ESP32.

## 9. Arquitectura de comunicación

```text
ESP32
  |
  | Wi-Fi / UDP
  |
  v
micro-ROS Agent (Docker)
  |
  v
ROS 2 Jazzy
```

El ESP32 se comunica con el ordenador mediante Wi-Fi. El micro-ROS Agent conecta el dispositivo con ROS 2.

El USB se utiliza para alimentar la placa, cargar el firmware y consultar el monitor serie. La comunicación micro-ROS continúa funcionando por Wi-Fi aunque se desconecte el USB, siempre que la placa tenga alimentación externa y el agente siga ejecutándose.

## 10. Estructura del proyecto

```text
yoshi_esp32_microros/
├── .gitignore
├── README.md
└── int32_sub_pub/
    ├── .gitignore
    ├── CMakeLists.txt
    ├── sdkconfig.defaults
    └── main/
        ├── CMakeLists.txt
        ├── Kconfig.projbuild
        ├── component.mk
        ├── idf_component.yml
        └── main.c
```

Los archivos generados localmente durante la compilación, como `build/`, `managed_components/` y `sdkconfig`, no deben añadirse al repositorio.