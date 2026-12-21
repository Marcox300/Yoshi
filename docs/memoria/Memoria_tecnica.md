# Memoria técnica del proyecto yoshi

**Versión de trabajo:** 21 de diciembre de 2026  
**Asignatura:** Mecatrónica, Universidad Rey Juan Carlos  
**Autores:** José Luis Laria Urbina, Marcos Moreno Pérez, Miguel Ángel Giraldo Chicaiza y Villasmil Javier González  
**Estado:** borrador en desarrollo. La memoria v2 original se conserva íntegra y sin modificar en referencias. Este documento mantiene la progresión desde las alternativas y previsiones hasta las consecuencias del CAD, la fabricación y la integración. Se distinguen estimaciones de CAD y simulación de resultados físicos. Se añadirán fotografías y vídeos posteriormente.

## Resumen

yoshi es un robot hexápodo diseñado para aproximarse de forma autónoma a una escalera y superar un peldaño mediante un mecanismo de salto con bandas elásticas. Dos motores N20 mueven las patas; un cabrestante JGA25-370 tensa el lanzador y un servo SG90 libera el pestillo. La percepción frontal utiliza dos sensores ToF y la orientación una IMU GY-85 (acelerómetro ADXL345 y giróscopo ITG-3205). Una ESP32 ejecuta el firmware y comunica la telemetría mediante micro-ROS y ROS 2.

El diseño evolucionó desde distintas propuestas de trepa y locomoción hasta una solución que separa el desplazamiento del ascenso: un hexápodo camina hasta la escalera y un lanzador elástico ejecuta el salto. El CAD utilizado en los estudios estima unas dimensiones de 186 × 244 × 223 mm y una masa de 998 g; el equipo informa que el prototipo construido pesa aproximadamente 750 g. La diferencia se debe documentar indicando qué elementos y batería incluye cada medición. En MuJoCo, una campaña de 100 saltos aleatorizados obtuvo una tasa simulada de llegada al peldaño del 77 % al disparar desde 180 mm. Esta cifra describe el modelo y no es una tasa experimental del robot físico.

La integración combina diseño mecánico, electrónica, firmware con FreeRTOS, telemetría ROS 2 y un gemelo digital en Gazebo/RViz2. La memoria se completará con mediciones y resultados de ensayos físicos.

## 1. Introducción y objetivos

### 1.1 Problema y requisitos

El reto consiste en construir un robot compacto capaz de desplazarse por el suelo y subir un escalón sin utilizar ruedas como medio principal de locomoción. Los requisitos del proyecto incluyen:

| Requisito | Criterio |
|---|---|
| Dimensiones | No superar 250 × 250 × 250 mm en la configuración exigida para la evaluación. |
| Alimentación | Baterías recargables; sin cable de alimentación durante la prueba. |
| Estructura | Fabricación propia y decisiones justificadas técnicamente. |
| Componentes comerciales | Permitidos para actuadores, sensores y electrónica. |
| Diseño | No editar ni modificar diseños existentes para usarlos como solución final. |
| Interfaz | Forma básica de iniciar y detener la dinámica y señalización visual. |
| Seguridad | Controlar la energía almacenada en el lanzador y despejar la trayectoria antes del salto. |

La geometría de CAD citada más adelante cabe en el cubo de 250 mm en posición de salida. La anchura calculada, 244 mm, es la dimensión más ajustada; hay que verificarla en el robot fabricado y en la configuración concreta de evaluación.

### 1.2 Objetivos

El objetivo general es diseñar, fabricar e integrar un robot capaz de aproximarse a una escalera, reconocer y alinearse con la contrahuella y superar un peldaño mediante un salto controlado, dentro del volumen permitido y con alimentación autónoma.

Los objetivos específicos son diseñar una locomoción estable; desarrollar el lanzador; integrar motores, sensores, drivers, batería y ESP32; implementar una máquina de estados; simular la marcha y el salto; y comparar el modelo con pruebas físicas.

## 2. Evolución conceptual y decisiones de diseño

### 2.1 Alternativas estudiadas

En la fase conceptual se estudiaron mecanismos de patas —como cinco barras, Klann y Theo Jansen— y varias formas de subir el escalón:

- **Grúa:** patas para desplazarse y cremallera para elevar el cuerpo. Se descartó por depender de la contrahuella y del espacio necesario para el riel.
- **Escalador con brazos:** se engancharía al escalón para izarse. Retirar los brazos y mantener la estabilidad complicaba el diseño.
- **Gusano:** cuatro segmentos articulados por servos y ventosas en los extremos; avanzaría fijando las ventosas de forma alterna y arqueando el cuerpo. Los cálculos de bombas, tuberías, ventosas y articulaciones mostraron dificultades de tamaño, fuerza e integración.
- **Gecko trepador:** articulación central y extremidades con ventosas y bombas de vacío. Se descartó por complejidad y volumen.
- **Saltador de dos patas con muelles:** almacenaría energía en resortes comprimidos por motores. El par necesario y la repetibilidad del salto planteaban dificultades.
- **Saltarín / yoshi:** solución posterior que separa locomoción y ascenso: un hexápodo camina hasta la escalera y un lanzador de bandas elásticas supera el peldaño.

La matriz QFD y de selección original consideró tamaño, funcionalidad, sencillez y creatividad. En una primera iteración se prefirió el concepto Gusano; los problemas de volumen y fuerza motivaron volver a estudiar el salto y desarrollar la solución híbrida. Se incorporarán la matriz y los bocetos originales como figuras.

El concepto Gusano se estimó en torno a 150 € en materiales y componentes. El coste provenía de combinar varios servos, bombas de vacío, válvulas, ventosas, tubos y una estructura articulada, además de la electrónica y la alimentación. Era una estimación preliminar, no una compra realizada. El sistema también añadía peso, consumo y piezas que debían integrarse y mantenerse; por ello, el equipo lo descartó frente a una solución mecánica más sencilla.

### 2.2 Cálculos preliminares de alternativas descartadas

Para explorar las ventosas se estimó la fuerza necesaria para sostener un robot de 0,8 kg con un coeficiente de fricción de 0,5:

F = (m · g) / μ ≈ (0,8 × 9,81) / 0,5 = 15,7 N.

Con un factor de seguridad de 3, la fuerza de diseño sería aproximadamente 47,1 N. Con una depresión estimada de 50 kPa, el área necesaria sería 9,42 cm², equivalente a una ventosa circular de unos 3,46 cm de diámetro. Estas cifras corresponden al concepto de ventosas descartado, no al robot final.

También se estimó un par de 0,34 N·m (aprox. 3,5 kg·cm) para levantar media masa de 0,35 kg a 0,1 m. El cálculo sirvió para explorar la selección de servos del concepto articulado; no describe el par de los motores N20 de la solución final.

### 2.3 Cambio de criterio

El tamaño y la complejidad de las alternativas de trepa llevaron a priorizar una arquitectura más sencilla: caminar hasta la escalera y saltar un peldaño con un lanzador elástico. El coste se añadió como criterio práctico. La memoria de noviembre estimaba inicialmente entre 115 y 210 € en compras; reutilizar material y buscar componentes económicos reducía la previsión a unos 100 € o menos. Son presupuestos históricos, no el coste final contabilizado.

## 3. Diseño mecánico

### 3.1 Arquitectura

yoshi consta de un chasis que soporta batería, electrónica, sensores y mecanismos; seis patas, tres a cada lado, accionadas por un motor N20 por lado; y un lanzador inclinado montado sobre el chasis. El lanzador incluye un carro que se desplaza por dos varillas de acero de Ø8 mm, cuatro tiras de látex, cabrestante, gancho de retención accionado por un servo y un pie de salto con puntales.

La cuña del CAD está inclinada 25°, por lo que la dirección de empuje es de aproximadamente 65° respecto al suelo. El centro de masas se diseñó próximo a la línea de empuje para reducir el giro durante el vuelo.

### 3.2 Modularidad y facilidad de reparación

Como consecuencia de la evolución del diseño hacia la fabricación, se priorizó dividir el robot en subconjuntos: base y electrónica, módulos laterales de patas y conjunto del lanzador. La intención es acceder a motores, sustituir piezas impresas o reparar el cabrestante sin desmontar el robot completo. La misma organización permite revisar sensores, drivers y alimentación por bloques. Las fotos finales deberán mostrar cómo se separan los módulos y qué conectores facilitan la reparación.

### 3.3 Locomoción

Se seleccionó un hexápodo con tres patas por lado para mantener varios puntos de apoyo a lo largo del cuerpo. Un motor N20 mueve cada lado mediante una manivela, de modo que las patas de ese lado quedan sincronizadas mecánicamente. Las patas delantera y trasera se articulan mediante bielas; la pata central utiliza un balancín y va desfasada respecto a las otras.

La comparación de simulación del 13 de noviembre favoreció el hexápodo con N20 frente a la opción de cuatro barras: se estimaron 82 mm/s de marcha frente a 35 mm/s, y 30°/s de giro frente a 8°/s. Al añadir 150 g, la velocidad estimada del hexápodo con N20 pasó de 82 a 81 mm/s. Son resultados del modelo en esa configuración, no medidas de velocidad del robot construido.

### 3.4 Mecanismo de salto y lanzador

La secuencia mecánica es: el cabrestante recoge la cuerda y desplaza el carro; el carro estira cuatro tiras de tubo de látex de 6 × 9 mm; el gancho retiene el carro; el servo libera el pestillo y las bandas impulsan los puntales y el pie de salto; tras aterrizar, el cabrestante vuelve a cargar el mecanismo.

La bobina del motor recoge la cuerda y la polea superior cambia su dirección para guiar la tracción a lo largo del bastidor hasta el carro. El rodillo del pestillo guía el contacto con el gancho. La disposición permite transmitir el esfuerzo del motor al carro manteniendo el mecanismo dentro de la altura del chasis. La ventaja mecánica depende del recorrido exacto de la cuerda y del número de ramales que sostienen el carro; se añadirá un GIF del montaje para mostrar ese recorrido y confirmar la relación de transmisión, sin asignar un factor de multiplicación hasta medirlo.

La interacción con el suelo y el deslizamiento del carro se describen como consecuencias del montaje en la sección de integración.

La altura del conjunto debe mantenerse dentro del límite del reto: el CAD de referencia mide 223 mm en posición de salida, dejando 27 mm hasta el máximo de 250 mm. El lanzador se inclina 25° y proyecta el pie aproximadamente a 65°; la simulación estima una elevación del centro de masas de 266 mm durante el salto. La altura real del prototipo y el punto de contacto del pie deben medirse y añadirse junto con el GIF.

El diseño original contemplaba un final de carrera para detectar el enganche del pestillo y detener el cabrestante antes de que el motor se bloqueara. Durante la integración posterior, la fuerza disponible del motor de carga no permitió llegar de forma fiable a esa posición; por ello, el final de carrera no se usa en la configuración actual y la recarga se estima por tiempo. La incidencia se detalla en las consecuencias de integración.

### 3.5 Fabricación, masa y dimensiones

Las piezas estructurales se diseñaron para impresión 3D en PLA. El diseño original especificaba aproximadamente un 20 % de relleno y tres paredes, con cinco paredes en piezas sometidas a carga, como la base del lanzador, el carro, el puente y el pie. Otros elementos incluyen varillas guía de acero, puntales de carbono, tornillería, rodamientos y látex.

El análisis del CAD jordan.FCStd estima:

| Parámetro | Estimación de diseño |
|---|---:|
| Dimensiones de salida (largo × ancho × alto) | 186 × 244 × 223 mm |
| Masa total estimada por CAD | 998 g |
| Masa aproximada informada del prototipo | 750 g |
| Masa de la parte móvil impulsada por las bandas | 72 g |
| Centro de masas respecto a la línea de empuje | +4,6 mm |
| Desplazamiento lateral del centro de masas | 0,4 mm |
| Margen de anchura dentro del cubo de 250 mm | 6 mm |

La masa de CAD se calculó principalmente a partir del volumen y una densidad efectiva de impresión. Como consecuencia de la fabricación, el equipo informa un peso aproximado de 750 g para el prototipo, frente a los 998 g estimados en CAD. Debe registrarse cómo se midió y si incluye batería y lanzador cargado para explicar la diferencia. La anchura es especialmente crítica: tuercas, cables o accesorios que sobresalgan pueden incumplir el volumen.

Durante las pruebas de apoyo, se añadieron gomas bajo los puntos de contacto del lanzador para aumentar el rozamiento con el suelo y reducir el deslizamiento al liberar las bandas. También se lubrican las barras guía de Ø8 mm para que el carro se desplace con menos rozamiento y no se atasque durante la carga. Estas medidas de montaje son consecuencias prácticas del primer diseño y deben aparecer en las instrucciones de mantenimiento.

**Figura pendiente:** vista general del robot físico y comparación con el volumen límite de 250 mm.  
**Figura pendiente:** detalle del mecanismo de patas, carro, guías, bandas, gancho y pie de salto.  
**GIF pendiente:** recorrido de la cuerda por la bobina y las poleas durante la carga.

## 4. Simulación y resultados de diseño

### 4.1 MuJoCo

El modelo de MuJoCo se construyó a partir del CAD y reproduce patas, chasis, lanzador, masa móvil y contactos. Las bandas no se modelan como geometría: se representa su fuerza con un modelo elástico neo-Hookeano aplicado al carro. El modelo usado en el estudio consideró cuatro tiras de látex, una devolución del 85 % de la energía al liberarlas, una restricción para el pestillo y motores de patas mediante una relación par-velocidad.

Entre las hipótesis y limitaciones están el modelado de la goma y la fricción, la omisión de flexión estructural y del arrastre del cable sobre el pie, y el uso de masas y propiedades de material estimadas. Los resultados sirven para comparar alternativas y guiar pruebas; no sustituyen las mediciones del robot real.

### 4.2 Resultados de simulación

En 100 saltos aleatorizados para cada distancia, contando como éxito cualquier aterrizaje sobre el peldaño:

| Distancia de disparo a la contrahuella | Limpio | En pared | Irregular | Fallo | Sobre el peldaño |
|---:|---:|---:|---:|---:|---:|
| 150 mm | 27 | 9 | 26 | 38 | 62 % |
| 180 mm | 27 | 12 | 38 | 23 | 77 % |
| 210 mm | 20 | 8 | 46 | 26 | 74 % |

La configuración de 180 mm fue la mejor de las tres ensayadas en el modelo. En una simulación representativa a esa distancia, las bandas almacenaron aproximadamente 4,3 J, la velocidad de despegue fue de unos 2,2 m/s y el ángulo de unos 63°. El centro de masas ascendió alrededor de 266 mm. Estas cifras dependen de los parámetros simulados.

La comparación de alturas de patas mostró una marcha estimada cercana a 82 mm/s con la geometría nominal. Bajar las patas hasta 2 mm mantuvo una marcha semejante; a partir de 2,5 mm se observó un aumento notable del cabeceo. Pequeñas diferencias entre CAD y montaje pueden alterar el resultado.

## 5. Diseño e integración electrónica

### 5.1 Arquitectura y componentes

La arquitectura utiliza una batería recargable y un interruptor principal. La alimentación se distribuye a los drivers de motor y a un convertidor reductor para la electrónica de control, sensores y servo. La ESP32 ejecuta el firmware; los TB6612FNG accionan los motores y el bus I²C conecta los sensores.

| Componente | Cantidad | Función |
|---|---:|---|
| ESP32 | 1 | Control del robot y comunicación micro-ROS |
| TB6612FNG | 2 | Accionamiento de los motores N20 y del cabrestante |
| Motorreductores N20 | 2 | Locomoción, uno por lado |
| Motor JGA25-370 | 1 | Cabrestante del lanzador |
| Servo SG90 | 1 | Liberación del gancho |
| Sensores VL53L0X | 2 | Distancia frontal izquierda y derecha |
| IMU GY-85 (ADXL345 + ITG-3205; magnetómetro sin usar) | 1 | Aceleración, velocidad angular y orientación |
| Sensores ópticos ITR9608 | 2 | Lectura de discos ranurados de las patas |
| Batería recargable | 1 | Alimentación autónoma |
| Convertidor reductor | 1 | Alimentación regulada de lógica y servo |

La documentación actual describe una batería NiMH de 6 V y 2400 mAh. La memoria conceptual anterior consideró también una batería LiPo 2S; esa alternativa no debe confundirse con la configuración posterior. Se debe confirmar la batería realmente instalada y registrar tensión y capacidad medidas.

La distribución se organiza en tres líneas de tensión: 6 V nominales de batería para la entrada de potencia de los drivers de motor; 5 V regulados para VIN de la ESP32 y el servo; y 3,3 V para la lógica de los TB6612FNG, los sensores, encoders y señales de baja tensión. Las masas deben compartir una referencia común para que las señales de control funcionen correctamente. La salida de 5 V debe comprobarse bajo carga, especialmente cuando se mueve el servo.

![Esquema de cableado electrónico del prototipo](../../electronics/fritzing/montaje_fritzing.png)

*Figura: esquema Fritzing del cableado y de las tres líneas de alimentación. Añadir también fotografías reales de la electrónica montada cuando estén disponibles.*

Los dos sensores ToF comparten dirección I²C de fábrica; se inicializan usando sus líneas XSHUT para asignar direcciones diferentes. La IMU contribuye al mantenimiento del rumbo y a comprobar la inclinación durante el aterrizaje. Como la ESP32 tiene un número limitado de GPIO disponibles para los actuadores y encoders, se conectaron los sensores al bus I²C común (SDA/SCL) en vez de dedicar pines independientes a cada dispositivo. Las líneas XSHUT permiten arrancar los ToF de uno en uno y evitar el conflicto de dirección.

### 5.2 Encoders y sensado

Se diseñaron discos ranurados y soportes para sensores ópticos. Cada ITR9608 proporciona una señal de un canal. Con 20 huecos, el firmware cuenta pulsos y calcula el índice de ranura; la señal de un solo canal no mide directamente el sentido, que se estima usando la orden de movimiento del motor. Esta limitación puede afectar la odometría si la rueda se mueve externamente o si el sentido real no coincide con la orden.

La lectura de encoder requirió diseñar soportes y discos propios y ajustar la alineación entre el sensor y las ranuras. Las incidencias principales fueron conseguir una señal estable y distinguir correctamente avance y retroceso. Al tener un solo canal por rueda, el firmware no obtiene el sentido directamente; por tanto, el conteo puede perder precisión si la rueda se mueve por inercia o a mano.

El motor del cabrestante no proporcionó fuerza suficiente para completar de forma fiable la carga del lanzador en las condiciones probadas. Por este motivo, el final de carrera no llegó a ser una referencia útil para detener la carga y permanece sin asignar en la configuración de firmware; la recarga posterior al salto se estima por tiempo. Esta limitación debe tratarse como una incidencia de integración y no como una detección confirmada de carga completa.

El mapa de pines y el esquema de conexiones se documentan en el [README de electrónica](../../electronics/README.md) y en el firmware. Se incorporarán el esquema eléctrico final, la distribución de alimentación y fotografías del cableado una vez confirmados en el robot.

**Figura pendiente:** fotografía real de la electrónica montada, conectores, discos de encoder y soporte de los sensores.

## 6. Firmware y comunicaciones

### 6.1 Organización

**FreeRTOS es una parte importante de la arquitectura:** permite ejecutar control, sensado y comunicación en tareas concurrentes y mantener la actualización del movimiento separada de las operaciones de red. Las tareas de control, ToF e IMU se asignan al core 1; la tarea de micro-ROS y la conectividad de red se mantienen en el core 0. Los datos compartidos se protegen mediante un mutex.

| Tarea | Core | Prioridad documentada | Periodo / función |
|---|---:|---:|---|
| Control | 1 | 8 | 10 ms (100 Hz); actualiza motores, salto y odometría. Ejecuta la misión a 20 Hz. |
| ToF | 1 | 7 | Lectura secuencial de sensores; la medición bloqueante reduce su frecuencia efectiva. |
| IMU | 1 | 6 | 10 ms (100 Hz). |
| micro-ROS | 0 | 5 en la configuración documentada | Publicación con periodo base de 20 ms y reconexión al agente. |

La cadencia configurada no garantiza que todas las mediciones se produzcan a esa frecuencia: las lecturas ToF pueden bloquear unos 33 ms por sensor. La tarea de control conserva su periodo con vTaskDelayUntil, y el mutex de RobotState protege las muestras compartidas entre sensado, control y publicación.

### 6.2 Máquina de estados

La misión autónoma contempla inicialización, espera, aproximación, evasión de obstáculos, alineación, comprobación del entorno, aparcamiento de patas, preparación del salto, disparo, vuelo, comprobación del aterrizaje, recarga y fin. Los estados expuestos en el topic de misión son:

INIT, IDLE, APPROACH, AVOID, ALIGN, PARK, ARM, FIRE, FLIGHT, LAND_CHECK, REWIND, DONE, ERROR, SCAN y SIDESTEP.

La comprobación SCAN toma lecturas al orientar el robot a +25°, −25° y 0°. Si la geometría observada no corresponde a una escalera, la misión puede intentar rodear el obstáculo mediante SIDESTEP. La distancia lateral se basa en los encoders y requiere calibración. El botón BOOT inicia la misión desde IDLE; durante una misión solicita la parada y lleva el estado a ERROR.

### 6.3 Topics ROS 2

La ESP32 publica telemetría bajo el espacio de nombres /yoshi:

| Topic | Tipo | Contenido |
|---|---|---|
| /yoshi/imu/data | sensor_msgs/msg/Imu | Orientación, aceleración y velocidad angular |
| /yoshi/range/left, /yoshi/range/right | sensor_msgs/msg/Range | Distancias de los dos sensores ToF |
| /yoshi/joint_states | sensor_msgs/msg/JointState | Manivelas, carro estimado, servo e índices de encoder |
| /yoshi/odom | nav_msgs/msg/Odometry | Odometría estimada |
| /yoshi/mission/state | std_msgs/msg/Int8 | Estado de misión codificado como entero |
| /yoshi/jump/state | std_msgs/msg/Int8 | Estado del lanzador codificado como entero |

El carro del lanzador no dispone actualmente de un sensor de posición dedicado; su posición se estima a partir de estados y tiempos. El topic no debe interpretarse como una medida directa del desplazamiento físico del carro.

La asignación completa de los valores Int8 y sus frecuencias se recoge en el [manual de usuario](Manual_de_usuario.md) y el [README del firmware](../../robotica/yoshi_esp32_microros/yoshi_firmware/README.md).

La comunicación con ROS 2 se realiza mediante micro-ROS: la ESP32 publica los datos a través de la red hacia un agente micro-ROS, que los hace disponibles como topics ROS 2 para las herramientas del ordenador. El gemelo digital se suscribe a esos topics para visualizar el robot; la telemetría permite observarlo, pero no equivale por sí sola a una orden de control.

## 7. Gemelo digital ROS 2 / Gazebo

El workspace de ROS 2 y Gazebo puede simular el robot y sus sensores, o visualizar en vivo la telemetría de la ESP32. En modo espejo, el nodo del gemelo digital se suscribe a los topics de articulaciones, odometría, IMU y estados, resuelve la cinemática de las patas y representa la postura y el salto en Gazebo/RViz2. El modo espejo es de visualización: no ordena movimiento al robot real.

La consola yoshi_cli y el topic /cmd_vel permiten teleoperar la simulación. Para ensayos de electrónica existe un firmware diferente en electronics/prueba_electronica y el programa pc_control_motores.py; esta vía acciona directamente los actuadores para pruebas y no ejecuta la misión autónoma. Los procedimientos se detallan en el [manual de usuario](Manual_de_usuario.md).

**Figura pendiente:** captura del gemelo digital mostrando la marcha y el salto.  
**Vídeo pendiente:** comparación sincronizada del robot físico y su gemelo digital.

## 8. Integración y pruebas

### 8.1 Evidencia registrada

La memoria de referencia contiene principalmente resultados de simulación y planificación. No se deben presentar como pruebas físicas los resultados modelados.

| Prueba | Evidencia disponible | Resultado registrado | Pendiente |
|---|---|---|---|
| Selección de locomoción | Comparación de simulación | Hexápodo con N20 favorecido por velocidad y giro | Añadir configuración exacta y repetir si cambió el CAD |
| Tamaño y masa | CAD / prototipo | 186 × 244 × 223 mm y 998 g estimados por CAD; el equipo informa unos 750 g en el prototipo | Registrar medición, configuración y dimensiones físicas |
| Marcha | MuJoCo | ≈82 mm/s en configuración de referencia | Medir velocidad y desviación físicas |
| Salto aleatorizado | MuJoCo, 100 intentos por distancia | 77 % sobre el peldaño a 180 mm | Realizar ensayos físicos |
| Sensores y electrónica | Firmware de pruebas | Se documentan módulos y procedimientos | Añadir medidas y resultados |
| Misión integrada | Firmware / simulación | Máquina de estados implementada | Registrar ensayos completos en el robot |

### 8.2 Registro de pruebas físicas

Completar una fila por sesión y guardar los vídeos originales con fecha. Definir los criterios de éxito antes de contar las pruebas.

| Fecha | Configuración / batería | Distancia inicial | Intentos | Aterrizajes sobre peldaño | Fallos / incidencias | Evidencia |
|---|---|---:|---:|---:|---|---|
| Pendiente | Pendiente | Pendiente | Pendiente | Pendiente | Pendiente | Vídeo/fotos pendientes |

**Fotos pendientes:** robot completo, aproximación a la escalera, configuración electrónica y mecanismo de salto.  
**Vídeos pendientes:** teleoperación de pruebas, marcha, secuencia de salto y ensayos fallidos relevantes.

### 8.3 Consecuencias observadas durante la integración

La integración posterior al diseño de la memoria v2 permitió contrastar las previsiones con el prototipo y produjo estos cambios:

| Previsión o problema | Consecuencia en el prototipo |
|---|---|
| El CAD estimaba 998 g | El equipo informa una masa aproximada de 750 g. Hay que documentar qué configuración se pesó y reconciliarla con la estimación CAD. |
| El lanzador podía deslizarse al liberar las bandas | Se añadieron apoyos de goma bajo sus puntos de contacto para aumentar el rozamiento con el suelo. |
| El carro debía desplazarse por las guías | Se lubrican las barras de acero para reducir el rozamiento y evitar atascos; falta registrar lubricante e intervalo de mantenimiento. |
| Los encoders ópticos debían informar el giro de las patas | La lectura de un solo canal no detecta directamente el sentido; el firmware lo infiere de la orden al motor, con la limitación descrita en la sección electrónica. |
| La carga debía detenerse al detectar el pestillo | El motor del cabrestante no tuvo potencia suficiente para completar la carga de forma fiable; el final de carrera no se usa y la recarga se estima por tiempo. |
| El prototipo debía ser mantenible | Se mantuvieron módulos mecánicos y eléctricos separados para facilitar acceso, sustitución y reparación. |

El coste real del prototipo y el comportamiento del lanzador deben respaldarse con la lista de materiales, fotografías y vídeos cuando estén disponibles.


## 9. Presupuesto y planificación

### 9.1 Presupuesto histórico

El presupuesto preliminar de noviembre de 2026 estimaba entre 115 y 210 € para compras, incluyendo electrónica, mecánica del lanzador, tornillería y PLA. La propuesta de reducción mediante reutilización de ESP32, sensores, servo, batería y cableado, compras económicas y posible uso de motores disponibles apuntaba a unos 100 € o menos. No es un cierre contable: debe sustituirse por una lista de compras y costes reales.

| Partida | Estimación inicial | Estimación optimizada |
|---|---:|---:|
| Motores y electrónica por comprar | 45–75 € | ≈29 € |
| Mecánica del lanzador | 37–80 € | ≤37 € |
| Tornillería e insertos | 24–38 € | ≈24 € |
| PLA | 10–15 € | ≈10 € |
| Total estimado | ≈115–210 € | ≈100 € o menos |

### 9.2 Hitos y desviaciones

La planificación original registró estos hitos: 15 de octubre, primer modelo conceptual; 27 de octubre, CAD de patas y pruebas de tolerancia; 2 de noviembre, primer CAD completo; 9 de noviembre, revisión de patas; 13 de noviembre, elección de hexápodo con motores N20; 14 de noviembre, CAD mecánico comprobado por simulación; y 24 de noviembre, mapeado electrónico en FreeCAD y KiCad.

El plan dividía el trabajo entre mecánica, electrónica y programación, con fabricación e integración previstas para noviembre y pruebas físicas en diciembre. En la autoevaluación grupal se identificaron como dificultades el tiempo dedicado al diseño inicial, la espera de componentes y los retrasos de diseño. Se debe completar qué hitos se cumplieron realmente y en qué fechas, diferenciándolos del plan inicial.

## 10. Seguridad, riesgos y mantenimiento

- Las bandas elásticas almacenan energía. Mantener a las personas fuera de la trayectoria de lanzamiento y manipular el mecanismo solo con el procedimiento acordado.
- Antes de teleoperar, inmovilizar o elevar el chasis y comprobar que las patas, el cabrestante y el servo puedan moverse sin atrapar cables ni dedos.
- Desconectar la batería antes de modificar el cableado, drivers, sensores o mecanismo.
- No asumir que el final de carrera detiene el cabrestante: no está asignado en la configuración actual; la carga posterior se basa en tiempo.
- Probar la parada de misión y el interruptor principal antes de cualquier ensayo de salto.
- Seguir el [manual de mantenimiento](Manual_de_mantenimiento.md) y registrar inspecciones, daños y cambios.

## 11. Conclusiones y trabajo futuro

El proceso de diseño condujo de alternativas de trepa basadas en ventosas o mecanismos articulados a una solución híbrida de locomoción hexápoda y salto elástico. Los estudios de CAD y simulación apoyaron la elección del hexápodo con motores N20 y localizaron riesgos de masa, anchura, alineación y variabilidad del aterrizaje. La integración con ESP32, micro-ROS y el gemelo digital proporciona una plataforma para observar estados y comparar simulación con el robot.

La conclusión definitiva depende de los ensayos físicos. El trabajo futuro inmediato es medir la masa y dimensiones reales, calibrar encoders y sensores, validar los tiempos del cabrestante y el comportamiento del botón, medir consumo y velocidad, y realizar una serie documentada de saltos. Después se podrá comparar cuantitativamente el modelo con el prototipo y priorizar mejoras mecánicas o de control.

## Referencias y material de apoyo

1. [*Mecatrónica – Memoria del Proyecto*, versión 2](referencias/Mecatronica_Memoria_v2.pdf), PDF interno de trabajo, 25 de noviembre de 2026. Se conserva íntegro y sin modificar. Fuente de la evolución conceptual, cálculos preliminares, datos de CAD, simulación, presupuesto y planificación aquí resumidos. Las cifras deben cotejarse con el estado final del robot.
2. [Documentación mecánica y presupuesto de masa/tamaño](../mechanical/README.md).
3. [Análisis CAD](../analysis/CAD_CHECK.md) y [presupuesto del robot](../mechanical/BUDGET.md).
4. [Documentación electrónica](../../electronics/README.md) y [pruebas electrónicas](../../electronics/prueba_electronica/README.md).
5. [Firmware ESP32 y micro-ROS](../../robotica/yoshi_esp32_microros/yoshi_firmware/README.md).
6. [Workspace ROS 2, simulación y gemelo digital](../../simulation/yoshi_ws/README.md).
7. [Simulación MuJoCo](../../simulation/mujoco/README.md).

## Anexos por completar

- Matriz QFD y criterios/pesos de selección.
- Bocetos de las alternativas y CAD final.
- Esquema eléctrico y mapa de pines final.
- Tablas de masa medida, dimensiones, consumo y pruebas.
- Fotografías del prototipo y de las pruebas.
- Vídeos de marcha, teleoperación, salto y comparación con el gemelo digital.

