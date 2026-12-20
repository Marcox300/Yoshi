# Manual de usuario — Scaler

**Estado: BORRADOR.** Revisar y completar después de validar la operación con el robot físico.

## 1. Descripción

Scaler es un robot hexápodo con un mecanismo de salto diseñado para aproximarse a una escalera, alinearse con el peldaño y superar un escalón mediante un lanzador elástico.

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

> **⚠️ ADVERTENCIA IMPORTANTE DE SEGURIDAD:** Mantén el mecanismo de salto descargado hasta el momento de uso. Cuando vayas a utilizarlo, coloca la catapulta y sus dos barras con sumo cuidado. Mantén a las personas alejadas del robot y de la trayectoria de lanzamiento durante la carga y el uso. No manipules el mecanismo mientras haya tensión almacenada.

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

El comportamiento exacto puede depender de la versión cargada en la ESP32. Consulta la [configuración actual del firmware](../../robotica/scaler_esp32_microros/scaler_firmware/README.md).

## 6. Parada y fin de uso

- Durante la misión, el botón BOOT solicita la parada según la máquina de estados del firmware.
- Para una parada física, utiliza el interruptor principal cuando sea seguro acercarse al robot.
- Al terminar, desconecta la alimentación antes de manipular motores, electrónica o el lanzador.
- Descarga de forma controlada la tensión almacenada en las bandas antes de guardar o desmontar el mecanismo.

## 7. Estados e indicadores

Completar con la interpretación de los LEDs y los topics de telemetría que se mostrarán al usuario. El firmware publica, entre otros, estados de misión y del mecanismo de salto.

| Estado / indicador | Significado | Acción del usuario |
|---|---|---|
| `IDLE` | Misión lista para empezar | Pulsar BOOT para iniciar |
| `DONE` | Misión terminada | Apagar y revisar el robot |
| `ERROR` | La misión se detuvo por un fallo o parada | Apagar si hace falta y revisar antes de reiniciar |

## 8. Limitaciones conocidas

- La carga posterior al salto se estima por tiempo; el final de carrera no está conectado en la configuración actual.
- La distancia de avance lateral, los tiempos del cabrestante y otros parámetros requieren calibración en el robot real.
- La simulación y el gemelo digital sirven de apoyo, pero no sustituyen las comprobaciones físicas.

## 9. Datos por completar

- Versión de firmware y fecha de esta revisión.
- Procedimiento validado de encendido, inicio, parada y apagado.
- Alcance y límites de la superficie de prueba.
- Significado de LEDs, mensajes y topics que verá el usuario.
- Fotografías o diagramas de puesta en marcha.
