# Manual de mantenimiento — yoshi

**Estado: BORRADOR.** Los intervalos y criterios de sustitución deben definirse tras las pruebas físicas.

## 1. Seguridad antes de intervenir

- Apagar el interruptor principal y desconectar la batería antes de trabajar en la electrónica o el cableado.
- Descargar de forma controlada la energía de las bandas y asegurar el carro del lanzador antes de tocar el gancho o el cabrestante.
- No alimentar la ESP32 por USB mientras la alimentación principal esté conectada, salvo que el procedimiento de pruebas lo requiera y esté validado.
- No bloquear motores con la mano ni mantener el cabrestante energizado contra un tope.

## 2. Inspección antes de cada sesión

- Revisar patas, uniones, barras, tornillos y fijaciones de los motores.
- Inspeccionar bandas elásticas, cordón del cabrestante, carro, guías, poleas y gancho.
- Comprobar que los encoders giren con las patas y que sus cables no interfieran con los enlaces móviles.
- Revisar conectores, aislamiento, polaridad, fijación de la batería y especialmente que los cables estén bien conectados, ya que al mantener las conexiones de los Dupont, puede haber algún cable flojo o suelto.
- Limpiar las ventanas de los sensores ToF y comprobar que la IMU esté firmemente fijada.
- Confirmar que la posición inicial del lanzador coincide con el estado que supone el firmware.

## 3. Mantenimiento periódico

Definir la periodicidad en horas de uso o ciclos, una vez se disponga de datos de desgaste.

| Elemento | Tarea | Intervalo | Criterio de sustitución |
|---|---|---|---|
| Patas, barras y uniones | Revisar holguras, grietas y deformación | Por definir | Por definir |
| Tornillería | Comprobar apriete y fijación | Por definir | Tornillo dañado o unión que no mantiene el ajuste |
| Bandas elásticas | Revisar cortes, pérdida de elasticidad y longitud | Antes de cada prueba de salto | Daño visible o pérdida de rendimiento |
| Cordón y cabrestante | Revisar desgaste, bobinado y fijación | Antes de cada prueba de salto | Deshilachado, deslizamiento o bobinado irregular |
| Servo y gancho | Revisar recorrido libre y enganche | Antes de cada prueba de salto | Atasco, holgura o liberación irregular |
| Motores y reductoras | Revisar ruido, calentamiento y fijaciones | Por definir | Ruido o temperatura anómalos; movimiento irregular |
| Encoders | Comprobar lectura y fijación del disco/sensor | Por definir | Lecturas intermitentes o desacopladas |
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

Se aconseja mucho el uso del multimetro a la hora de encontrar fallos en las conexiones o mal funcionamiento.

## 6. Registro de mantenimiento

| Fecha | Horas / ciclos | Elemento revisado | Trabajo realizado | Responsable | Observaciones |
|---|---:|---|---|---|---|
| | | | | | |

## 7. Identificación y esquema de alimentación

Consulta el [pinout y las conexiones](../../electronics/README.md)

Detalles a destacar:

- En nuestro montaje usamos empalmes de cables en vez de regleta de conexión, por lo que en caso de malfuncionamiento deberá revisar la soldadura.
- Debido a la alta utilización de pines, las señales de Linea de reloj (SCL) y linea de datos (SDA), se juntarán en un unico pin por tipo, usando un bus I2C para su utilización software.
- Existen 3 canales lineas de voltaje distintas, una primera de 6v (reductor de voltaje y drivers), 5v (esp32 y sg90), 3.3v (sensores, drivers y leds)

> Nota: Aclarar que este esquema es una referencia conceptual, en nuestro montaje final hay discrepancias respecto a ello, como los empalmes, pero se respetan las conexiones de los pines.

## 8. Mapa de pines esp32

La tabla completa de pines del ESP32 está en el [README de electronics](../../electronics/README.md#esp32-pinout), para mantenerla en un único sitio.

### Alimentación y tierras

- **GND común (todo unido):** GND ESP32 + GND protoboard + (−) batería + OUT− Mini 360.
- **TB6612FNG_1 / TB6612FNG_2:** `VM` = +VBAT 6V (tras switch/fusible), `VCC` = 3V3, `STBY` = 3V3, `GND` = GND común.
- **Motores DC:** conectados a las salidas del driver (`AO1/AO2`, `BO1/BO2`), **no** a GPIO directo.
- **ITR9608 (cada uno):** pin 1 (ánodo LED) → 3V3 por 330 Ω; pin 2 (cátodo) → GND; pin 4 (emisor) → GND; pin 3 (colector) → GPIO34/36 + pull-up 10 kΩ a 3V3.
- **Servo SG90:** rojo = 5V (OUT+ Mini 360), marrón/negro = GND común, naranja = GPIO13.
- **I2C sensores:** `SDA`=GPIO32, `SCL`=GPIO22, GND común, VCC según módulo (típ. 3V3).

> Nota: la sección 10 indica componentes no conectados en la construcción actual (winch JGA25-370/driver, final de carrera, encoder izquierdo). El mapa refleja el pinout del firmware.

## 9. Código de colores

Para facilitar el mantenimiento del circuito, hemos seguido un codigo de colores, con los colores de cables de los que disponiamos: 
- Rojo -> lineas de 6v, 5v y 3.3v.
- Negro -> tierra
- Verde -> motores, SDA
- Azul -> motores, SCL
- Amarillo -> lineas de datos sin "pareja"

Al no disponer de muchos mas colores, la distinción no es perfecta, pero es muy útil para diferenciar su uso.

## 10. Estado de componentes

Debido a la imposibilidad de utilizar el JGA27-370, para tensar la goma del saltador, decidimos no usarlos, por lo que nuestra construcción no dispone de la utilización de:
- JGA27-370
- Driver correspondiente a JGA27-370
- Final de carrera
- Encoder izquierdo

El encoder se debe al mal estado de los encoders de los que disponíamos, tras soldar 5 encoders, solo conseguimos hacer funcionar 1 y tomamos la decisión de realizar el control con solo uno.

## 11. Datos por completar

- Intervalos de mantenimiento basados en ciclos de uso.
- Pares de apriete, herramientas y lubricantes aprobados.
- Valores eléctricos nominales y límites de temperatura de los motores.
- Procedimiento de descarga y almacenamiento seguro del lanzador.
- Referencias y repuestos recomendados.
