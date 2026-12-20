#!/usr/bin/python3
"""
Nodo ROS 2 para leer e imprimir por pantalla los datos publicados por la ESP32 (micro-ROS).
Escucha:
  - /tof_distancia (std_msgs/msg/Int32): distancia medida por el VL53L0X en milimetros (-1 si fuera de rango / desconectado)
  - /prueba/log    (std_msgs/msg/String): mensajes detallados de estado y diagnostico de la ESP32

Uso:
  source /opt/ros/jazzy/setup.bash
  ./pc_lector_tof.py
"""

import os
import sys

# Si la terminal tiene activado el entorno virtual de ESP-IDF o Conda, relanzar con el Python del sistema (ROS 2 Jazzy)
if sys.executable != "/usr/bin/python3" and os.path.exists("/usr/bin/python3"):
    os.execv("/usr/bin/python3", ["/usr/bin/python3", __file__, *sys.argv[1:]])

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int32, String


class LectorEsp32Node(Node):
    def __init__(self):
        super().__init__("pc_lector_esp32")

        self.sub_dist = self.create_subscription(
            Int32,
            "/tof_distancia",
            self.cb_distancia,
            10,
        )
        self.sub_log = self.create_subscription(
            String,
            "/prueba/log",
            self.cb_log,
            10,
        )

        self.get_logger().info(
            "Esperando mensajes de la ESP32 en /tof_distancia y /prueba/log... (Ctrl+C para salir)"
        )

    def cb_distancia(self, msg: Int32):
        mm = msg.data
        if mm < 0:
            print("[/tof_distancia] Sensor sin lectura valida (fuera de rango o desconectado)")
        else:
            print(f"[/tof_distancia] Distancia = {mm:4d} mm ({mm / 10.0:5.1f} cm)")

    def cb_log(self, msg: String):
        print(f"[/prueba/log]    {msg.data}")


def main(args=None):
    rclpy.init(args=args)
    node = LectorEsp32Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        print("\nCerrando lector ROS 2...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
