# Memoria técnica — Scaler

**Estado: BORRADOR.** Completar con datos medidos, resultados, autores y referencias antes de la entrega.

## Portada

- Proyecto: Scaler, robot hexápodo saltador.
- Asignatura / institución: por completar.
- Integrantes: por completar.
- Tutoría: por completar.
- Fecha y versión: por completar.

## Resumen

Describir el objetivo del proyecto, la solución desarrollada, las pruebas realizadas y los resultados principales. Redactar al finalizar la memoria.

## 1. Introducción y objetivos

- Contexto y problema abordado.
- Objetivo general y objetivos específicos.
- Requisitos funcionales, mecánicos y de seguridad.
- Alcance y limitaciones del proyecto.

## 2. Alternativas y decisiones de diseño

### Locomoción

Se estudiaron varios mecanismos de locomoción, entre ellos mecanismos tipo Klann. Se seleccionó una configuración hexápoda por su estabilidad. Añadir la comparación de alternativas y los criterios usados para decidir.

### Mecanismo de salto

El diseño inicial presentó un problema con la distancia de las barras. Se probó una polea triple, pero el motor no tenía fuerza suficiente para cargar el mecanismo. La prueba no funcionó y se sustituyeron las barras por otras nuevas. Añadir medidas, fotografías y resultados de la configuración nueva.

### Encoders de las patas

Al no poder conseguir motores para las patas con encoders integrados, se diseñó un sistema de encoders propio. Añadir diseño, principio de lectura, montaje, resolución y calibración.

## 3. Diseño mecánico

- Arquitectura del andador hexápodo y transmisión desde los motores N20.
- Estructura del lanzador: carro, guías, barras, bandas, cabrestante, gancho y servo.
- Materiales, fabricación, tolerancias y montaje.
- CAD y análisis dimensional, de masa y centro de masas.
- Cambios realizados entre prototipos.

Material de apoyo: [documentación mecánica](../mechanical/README.md), [CAD_CHECK](../analysis/CAD_CHECK.md) y [notas de presentación](../README_presentacion_temporal.md).

## 4. Diseño electrónico

- Diagrama de bloques y alimentación.
- ESP32, drivers, motores, encoders, servo, ToF e IMU.
- Mapa de pines y cableado final.
- Protecciones, conectores y criterios de selección.
- Diferencias entre prototipo, pruebas electrónicas y montaje final.

Material de apoyo: [electrónica](../../electronics/README.md) y [pruebas archivadas](../../electronics/pruebas_realizadas/README.md).

## 5. Firmware y comunicaciones

- Organización del firmware y máquina de estados de la misión.
- Control de motores, encoders, sensores y mecanismo de salto.
- Micro-ROS, topics publicados y configuración de conexión.
- Parámetros ajustables y estrategia de parada ante errores.

Material de apoyo: [README del firmware](../../robotica/scaler_esp32_microros/scaler_firmware/README.md).

## 6. Simulación y gemelo digital

- Simulación mecánica MuJoCo.
- Descripción ROS 2 / Gazebo.
- Gemelo digital y conexión con micro-ROS.
- Supuestos, modelos físicos y limitaciones de las simulaciones.

Material de apoyo: [simulación MuJoCo](../../simulation/README.md) y [workspace ROS 2](../../scaler_ws/README.md).

## 7. Integración y pruebas

| Prueba | Configuración | Criterio de aceptación | Resultado | Evidencia |
|---|---|---|---|---|
| Motores y drivers | Por completar | Por completar | Por completar | Por completar |
| Encoders y marcha | Por completar | Por completar | Por completar | Por completar |
| Sensores ToF e IMU | Por completar | Por completar | Por completar | Por completar |
| Cabrestante y gancho | Por completar | Por completar | Por completar | Por completar |
| Salto en banco | Por completar | Por completar | Por completar | Por completar |
| Misión integrada | Por completar | Por completar | Por completar | Por completar |

## 8. Resultados y análisis

Presentar medidas reales, incertidumbres, incidencias, cambios entre iteraciones y comparación entre cálculo, simulación y experimento.

## 9. Seguridad, riesgos y mantenimiento

Incluir riesgos de energía almacenada en las bandas, alimentación de motores, operación cerca de personas y manipulación del lanzador. Referenciar el [manual de mantenimiento](Manual_de_mantenimiento.md).

## 10. Conclusiones y trabajo futuro

- Grado de cumplimiento de los objetivos.
- Decisiones que funcionaron y problemas encontrados.
- Mejoras prioritarias.

## Referencias y anexos

- Datasheets y bibliografía.
- Planos, esquemas, código y tablas de parámetros.
- Fotografías de prototipos y vídeos de pruebas.
- Registro de resultados y hojas de cálculo.
