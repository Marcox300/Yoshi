# Manual de mantenimiento — Scaler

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
- Revisar conectores, aislamiento, polaridad y fijación de la batería.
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

## 6. Registro de mantenimiento

| Fecha | Horas / ciclos | Elemento revisado | Trabajo realizado | Responsable | Observaciones |
|---|---:|---|---|---|---|
| | | | | | |

## 7. Datos por completar

- Intervalos de mantenimiento basados en ciclos de uso.
- Pares de apriete, herramientas y lubricantes aprobados.
- Valores eléctricos nominales y límites de temperatura de los motores.
- Procedimiento de descarga y almacenamiento seguro del lanzador.
- Referencias y repuestos recomendados.
