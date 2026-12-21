# yoshi

Repositorio del robot saltarín **yoshi** (*Your Obstacle Skipping Hexapod Independent*). Reúne diseño mecánico, electrónica, firmware, simulación y documentación.

## Estructura

| Carpeta | Contenido |
|---|---|
| [`robotica/`](robotica/) | Firmware ESP32 y utilidades micro-ROS. |
| [`simulation/yoshi_ws/`](simulation/yoshi_ws/) | Workspace ROS 2: descripción, simulación Gazebo y bringup. |
| [`models/`](models/) | Fuentes CAD, STL, mallas 3D y archivos preparados para impresión. |
| [`simulation/mujoco/`](simulation/mujoco/) | Simulación MuJoCo. |
| [`electronics/`](electronics/) | Diseño electrónico, cableado y pruebas. |
| [`models/scripts/`](models/scripts/) | Herramientas auxiliares, incluidos macros de FreeCAD. |
| [`config/`](config/) | Configuración compartida a nivel de repositorio. |
| [`docs/`](docs/) | Análisis, documentación mecánica y documentación de diseño. |
| [`resources/`](resources/) | Recursos compartidos que no pertenecen a un subsistema concreto. |

## Pruebas electrónicas

El proyecto ESP-IDF activo está en [`electronics/prueba_electronica/`](electronics/prueba_electronica/). Se conserva una copia íntegra de esa carpeta en [`electronics/pruebas_realizadas/prueba_electronica/`](electronics/pruebas_realizadas/prueba_electronica/) como archivo de las pruebas realizadas.

## Documentación

Consulta [`docs/README.md`](docs/README.md) para el índice de documentación, análisis y resultados.
