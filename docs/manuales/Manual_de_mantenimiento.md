# Manual de mantenimiento — yoshi

Guía de inspección preventiva para el montaje descrito en este proyecto. Los intervalos indicados son comprobaciones por sesión y por evento; no representan una vida útil validada de los componentes.

## 1. Seguridad antes de intervenir

- Apagar el interruptor principal y desconectar la batería antes de trabajar en la electrónica o el cableado.
- Descargar de forma controlada la energía de las bandas y asegurar el carro del lanzador antes de tocar el gancho o el cabrestante.
- No alimentar la ESP32 por USB mientras la alimentación principal esté conectada, salvo que el procedimiento de pruebas lo requiera y esté validado.
- No bloquear motores con la mano ni mantener el cabrestante energizado contra un tope.

## 2. Inspección antes de cada sesión

- Revisar patas, uniones, barras, tornillos y fijaciones de los motores.
- Inspeccionar bandas elásticas, cordón del cabrestante, carro, guías, poleas y gancho.
- Comprobar que los encoders giren con las patas y que sus cables no interfieran con los enlaces móviles.
- Revisar conectores, aislamiento, polaridad y fijación de la batería. Comprobar especialmente que los conectores Dupont y los empalmes no estén flojos.
- Limpiar las ventanas de los sensores ToF y comprobar que la IMU esté firmemente fijada.
- Confirmar que la posición inicial del lanzador coincide con el estado que supone el firmware.

## 3. Mantenimiento periódico

Realizar la inspección visual indicada antes de cada sesión y repetirla después de un salto, golpe, atasco o transporte. No se dispone de ensayos de vida para fijar una frecuencia de sustitución por horas o ciclos.

| Elemento | Tarea | Intervalo | Criterio de sustitución |
|---|---|---|---|
| Patas, barras y uniones | Revisar holguras, grietas y deformación | Antes de cada sesión y después de un golpe o salto | Grieta, deformación o unión con holgura que no se pueda corregir |
| Tornillería | Comprobar apriete y fijación | Antes de cada sesión y después de un golpe o salto | Tornillo dañado, rosca pasada o unión que no mantiene el ajuste |
| Bandas elásticas | Revisar cortes, pérdida de elasticidad y longitud | Antes de cada prueba de salto | Daño visible o pérdida de rendimiento |
| Cordón y cabrestante | Revisar desgaste, bobinado y fijación | Antes de cada prueba de salto | Deshilachado, deslizamiento o bobinado irregular |
| Servo y gancho | Revisar recorrido libre y enganche | Antes de cada prueba de salto | Atasco, holgura o liberación irregular |
| Motores y reductoras | Revisar ruido, calentamiento y fijaciones | Antes de cada sesión y después de una prueba prolongada | Ruido, olor, calentamiento anómalo o movimiento irregular; no hay umbrales térmicos documentados |
| Encoders | Comprobar lectura y fijación del disco/sensor | Antes de cada sesión y después de un golpe o desmontaje | Lecturas intermitentes, disco desplazado o sensor desacoplado |
| Sensores ToF e IMU | Limpiar y verificar lecturas | Antes de cada sesión | Lectura ausente o inestable tras revisar cableado |
| Batería y conexiones | Revisar tensión, conectores y cables | Antes de cada sesión | Hinchamiento, daño, falso contacto o tensión fuera del rango especificado |

## 4. Limpieza y almacenamiento

- Retirar polvo y suciedad con el robot apagado; evitar que entren residuos en reductoras, guías o sensores.
- No aplicar lubricante a bandas, cordón, superficies de fricción o sensores sin especificación del fabricante.
- Guardar el robot apagado, seco y con el lanzador descargado, salvo que exista un procedimiento de almacenamiento distinto validado.
- Guardar la batería según las indicaciones de su fabricante.

## 5. Diagnóstico inicial

| Síntoma | Revisiones iniciales |
|---|---|
| El robot no inicia | Alimentación, estado de la ESP32, inicialización de ToF/IMU y botón BOOT |
| El robot se desvía o las patas no aparcan | Conexiones y sentido de encoders, fijación de patas y configuración de la IMU |
| Lecturas ToF ausentes | Ventanas, alimentación, SDA/SCL, XSHUT y bus I2C |
| El cabrestante no carga | Batería, driver, cableado, cordón, bloqueo mecánico y duración configurada |
| El gancho no libera o no reengancha | Servo, geometría del gancho, carro, tensión de bandas y recorrido mecánico |

Si una revisión requiere manipular el lanzador, descargarlo antes de intervenir.

## 6. Registro de mantenimiento

| Fecha | Horas / ciclos | Elemento revisado | Trabajo realizado | Responsable | Observaciones |
|---|---:|---|---|---|---|
| | | | | | |

## 7. Identificación y esquema de alimentación

El esquema siguiente coincide con el montaje final. La alimentación usa una batería NiMH de 6 V, un convertidor ajustado a 5 V para la ESP32 y el servo, y la salida de 3,3 V de la ESP32 para la lógica y los sensores. Todas las tierras comparten referencia.

![Breadboard Wiring Diagram](../../electronics/fritzing/montaje_fritzing.png)

Detalles del montaje:

- Hay empalmes soldados; ante un fallo intermitente, revisar primero continuidad, aislamiento y estado de esas uniones.
- SDA y SCL son líneas compartidas del bus I²C de los dos ToF y la IMU.
- Los tres niveles de alimentación son la batería de 6 V para VM de los drivers, 5 V regulados para la ESP32 y el servo, y 3,3 V para lógica y sensores. No conectar motores directamente a GPIO.

El esquema no sustituye la comprobación de polaridad y tensión con multímetro antes de reconectar la batería.

## 8. Mapa de pines esp32

Pinout del montaje final. Las señales de los encoders se conectan como se indica en esta tabla.

| GPIO ESP32 | Destino | Conexión / nota |
|---|---|---|
| GPIO21 | TB6612FNG_1 `PWMA` | N20 izq (canal A); motor en `AO1/AO2` del driver |
| GPIO26 | TB6612FNG_1 `AIN1` | N20 izq |
| GPIO27 | TB6612FNG_1 `AIN2` | N20 izq |
| GPIO18 | TB6612FNG_1 `PWMB` | N20 der (canal B); motor en `BO1/BO2` del driver |
| GPIO19 | TB6612FNG_1 `BIN1` | N20 der |
| GPIO23 | TB6612FNG_1 `BIN2` | N20 der |
| GPIO34 | ITR9608 izq (colector, pin 3) | Entrada; pull-up externo 10 kΩ a 3V3 |
| GPIO36 (VP) | ITR9608 der (colector, pin 3) | Entrada; pull-up externo 10 kΩ a 3V3 |
| GPIO4 | TB6612FNG_2 `PWMA` | Winch JGA25-370 (canal A); motor en `AO1/AO2` del driver |
| GPIO5 | TB6612FNG_2 `AIN1` | Winch |
| GPIO2 | TB6612FNG_2 `AIN2` | Winch |
| GPIO13 | Servo SG90 señal (naranja) | VCC servo a 5V (OUT+ Mini 360), GND común |
| GPIO32 | I2C `SDA` | Bus compartido: VL53L0X izq/der + GY-85 |
| GPIO22 | I2C `SCL` | Bus compartido: VL53L0X izq/der + GY-85 |
| GPIO16 (RX2) | VL53L0X izq `XSHUT` (`SHUT/SHDN`) | Dirección reasignada a `0x30` |
| GPIO17 (TX2) | VL53L0X der `XSHUT` (`SHUT/SHDN`) | Dirección reasignada a `0x31` |
| GPIO33 | LED marcha | GPIO → 330 Ω → ánodo LED, cátodo a GND |
| GPIO14 | LED encendido | GPIO → 330 Ω → ánodo LED, cátodo a GND |
| GPIO12 | LED estado micro-ROS (opcional) | GPIO → 330 Ω → ánodo LED, cátodo a GND (referenciado, no configurado en código) |
| GPIO15 | — | Sin uso en este firmware |
| GPIO35 | — | Sin uso en este firmware |
| VN (GPIO39) | — | Sin uso en este firmware |
| EN | — | Enable/reset ESP32; no es señal GPIO del firmware |

### Alimentación y tierras

- **GND común (todo unido):** GND ESP32 + GND protoboard + (−) batería + OUT− Mini 360.
- **TB6612FNG_1 / TB6612FNG_2:** `VM` = +VBAT 6V (tras switch/fusible), `VCC` = 3V3, `STBY` = 3V3, `GND` = GND común.
- **Motores DC:** conectados a las salidas del driver (`AO1/AO2`, `BO1/BO2`), **no** a GPIO directo.
- **ITR9608 (cada uno):** pin 1 (ánodo LED) → 3V3 por 330 Ω; pin 2 (cátodo) → GND; pin 4 (emisor) → GND; pin 3 (colector) → GPIO34/36 + pull-up 10 kΩ a 3V3.
- **Servo SG90:** rojo = 5V (OUT+ Mini 360), marrón/negro = GND común, naranja = GPIO13.
- **I2C sensores:** `SDA`=GPIO32, `SCL`=GPIO22, GND común, VCC según módulo (típ. 3V3).

El pinout de esta tabla describe el montaje físico final. La configuración actual de `yoshi_firmware/include/yoshi/config.hpp` asigna los encoders al revés (izquierdo GPIO36 y derecho GPIO34). Antes de operar con ese firmware, hay que alinear la configuración con el cableado físico o corregir el cableado; no intercambiar señales sin comprobar el sentido de las ruedas.

## 9. Código de colores

Para facilitar el mantenimiento del circuito, se ha seguido este código de colores con los cables disponibles:
- Rojo: líneas de alimentación de 6 V, 5 V y 3,3 V.
- Negro: tierra.
- Verde: motores y SDA.
- Azul: motores y SCL.
- Amarillo: líneas de datos sin pareja.

Al no disponer de muchos mas colores, la distinción no es perfecta, pero es muy útil para diferenciar su uso.

## 10. Estado de componentes

El montaje final incluye el cabrestante JGA25-370 con su driver TB6612FNG_2, el final de carrera KW12-3 y los dos encoders de las patas indicados en el mapa de pines. La afirmación anterior sobre no disponer del JGA27-370 y del encoder izquierdo corresponde a una configuración previa y queda sustituida por el esquema final.

El firmware actual todavía no lee el KW12-3: `LATCH_PIN` está sin asignar y la carga se controla por tiempo. Tampoco usa un encoder del cabrestante; la presencia de ese encoder en el motor no implica que esté cableado o leído por el firmware.

## 11. Herramientas, valores y repuestos

- **Herramientas:** multímetro, llaves Allen métricas y destornilladores/llaves adecuados a la tornillería M1,6–M4 indicada en la [lista de materiales](../mechanical/BOM.md). Aislar la batería antes de usar herramientas sobre el cableado.
- **Pares de apriete:** el proyecto no especifica pares numéricos. Apretar las uniones hasta eliminar el juego sin deformar las piezas impresas ni dañar roscas; no aplicar un valor de par inventado.
- **Lubricación:** no lubricar bandas, cordón, superficies de fricción ni sensores. Para rodamientos o reductoras, seguir las indicaciones del fabricante; no hay un lubricante específico aprobado en la documentación del proyecto.
- **Valores eléctricos documentados:** batería NiMH de 6 V; salida del convertidor a 5 V; lógica a 3,3 V. No se documentan límites térmicos de los motores; detener la prueba ante calentamiento anómalo, olor, ruido o pérdida de fuerza y dejar enfriar antes de revisar.
- **Descarga y almacenamiento del lanzador:** mantener el equipo apagado y descargar el mecanismo antes de guardarlo. Para descargarlo, elevar el rodillo del gancho con el cabrestante, abrir el gancho con una herramienta no manual y soltar el cordón lentamente hasta que el carro quede abajo. Mantener cara y manos fuera del recorrido; consultar también la [guía de carro, bandas y cordón](../mechanical/CARRIAGE_ASSEMBLY.md).
- **Repuestos:** consultar cantidades y referencias en la [lista de materiales](../mechanical/BOM.md). Consumibles identificados: tubo de látex, cordón trenzado PE, fusibles, bridas y tornillería; sustituir cualquier pieza dañada por otra de la misma especificación.
