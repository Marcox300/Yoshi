#!/usr/bin/python3
"""
Control remoto por teclado (flechas) en ROS 2 para los 2 motores N20 de la ESP32 (micro-ROS + FreeRTOS).

Publica:
  - /cmd_vel     (geometry_msgs/msg/Twist): velocidad lineal (adelante/atras) y angular (rotar izq/der)
  - /prueba/cmd  (std_msgs/msg/String):     comandos auxiliares (stop, brake, zero, inv1, inv2)

Escucha:
  - /motores/telemetria (geometry_msgs/msg/Twist): PWM% actual, ticks y ticks/s de ambos encoders
  - /prueba/log         (std_msgs/msg/String):     mensajes de estado y diagnostico de la ESP32

Controles:
  - Flecha Arriba    (o W) : Mover ADELANTE
  - Flecha Abajo     (o S) : Mover ATRAS
  - Flecha Izquierda (o A) : ROTAR IZQUIERDA
  - Flecha Derecha   (o D) : ROTAR DERECHA
  - Espacio                : PARAR (coast) inmediato
  - B                      : FRENO ACTIVO (short brake en TB6612FNG)
  - + / -                  : Subir / bajar velocidad (10% .. 100%)
  - M                      : Cambiar modo Pulsacion (para al soltar) <-> Fijo/Crucero
  - 1 / 2                  : Invertir sentido del Motor 1 (Izq) o Motor 2 (Der) en caliente
  - Z                      : Poner encoders a 0
  - Q / Ctrl+C             : Parar motores y salir

Uso:
  1) En una terminal lanzar el agente micro-ROS:
       source /opt/ros/jazzy/setup.bash
       ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
  2) En otra terminal lanzar este control remoto:
       source /opt/ros/jazzy/setup.bash
       ./pc_control_motores.py
"""

import os
import sys

# Si la terminal tiene activado el entorno virtual de ESP-IDF o Conda, relanzar con el Python del sistema (ROS 2 Jazzy)
if sys.executable != "/usr/bin/python3" and os.path.exists("/usr/bin/python3"):
    os.execv("/usr/bin/python3", ["/usr/bin/python3", __file__, *sys.argv[1:]])

from collections import deque
import select
import termios
import threading
import time
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

# Ventana de auto-parada al soltar la tecla en modo Pulsacion (supera el retardo inicial de repeticion de Ubuntu ~500 ms)
HOLD_TIMEOUT_S = 0.65
PUBLISH_HZ = 20.0


class TeleopMotoresNode(Node):
    def __init__(self):
        super().__init__("pc_control_motores")

        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_cmd = self.create_publisher(String, "/prueba/cmd", 10)

        self.sub_tel = self.create_subscription(
            Twist,
            "/motores/telemetria",
            self.cb_telemetria,
            10,
        )
        self.sub_log = self.create_subscription(
            String,
            "/prueba/log",
            self.cb_log,
            10,
        )

        self.lock = threading.Lock()
        self.speed_pct = 60
        self.linear_dir = 0.0   # +1 adelante, -1 atras
        self.angular_dir = 0.0  # +1 rotar izq, -1 rotar der
        self.action_label = "PARADO"
        self.hold_mode = True   # True = para al soltar flecha, False = mantiene hasta Espacio
        self.last_key_time = 0.0
        self.sent_zero_after_timeout = True

        # Telemetria recibida de la ESP32
        self.esp_connected = False
        self.last_rx_time = 0.0
        self.ticks_izq = 0
        self.ticks_der = 0
        self.tps_izq = 0
        self.tps_der = 0
        self.pwm_izq = 0
        self.pwm_der = 0
        self.logs = deque(maxlen=6)

        self.timer = self.create_timer(1.0 / PUBLISH_HZ, self.on_publish_tick)

    def cb_telemetria(self, msg: Twist):
        with self.lock:
            self.esp_connected = True
            self.last_rx_time = time.monotonic()
            self.ticks_izq = int(round(msg.linear.x))
            self.ticks_der = int(round(msg.linear.y))
            self.tps_izq = int(round(msg.linear.z))
            self.pwm_izq = int(round(msg.angular.x))
            self.pwm_der = int(round(msg.angular.y))
            self.tps_der = int(round(msg.angular.z))

    def cb_log(self, msg: String):
        stamp = time.strftime("%H:%M:%S")
        with self.lock:
            self.esp_connected = True
            self.last_rx_time = time.monotonic()
            self.logs.append(f"[{stamp}] {msg.data}")

    def send_aux_cmd(self, text: str):
        msg = String()
        msg.data = text
        self.pub_cmd.publish(msg)

    def set_motion(self, lin_dir: float, ang_dir: float, label: str):
        now = time.monotonic()
        with self.lock:
            self.linear_dir = lin_dir
            self.angular_dir = ang_dir
            self.action_label = label
            self.last_key_time = now
            self.sent_zero_after_timeout = (lin_dir == 0.0 and ang_dir == 0.0)
            speed = self.speed_pct / 100.0

        twist = Twist()
        twist.linear.x = float(lin_dir * speed)
        twist.angular.z = float(ang_dir * speed)
        self.pub_vel.publish(twist)

    def stop_motors(self, brake: bool = False):
        with self.lock:
            self.linear_dir = 0.0
            self.angular_dir = 0.0
            self.action_label = "FRENO ACTIVO" if brake else "PARADO"
            self.sent_zero_after_timeout = True

        twist = Twist()
        self.pub_vel.publish(twist)
        self.send_aux_cmd("brake" if brake else "stop")

    def change_speed(self, delta: int):
        with self.lock:
            self.speed_pct = max(10, min(100, self.speed_pct + delta))

    def toggle_mode(self):
        with self.lock:
            self.hold_mode = not self.hold_mode
            if self.hold_mode:
                self.linear_dir = 0.0
                self.angular_dir = 0.0
                self.action_label = "PARADO"
                self.sent_zero_after_timeout = True
        if self.hold_mode:
            self.pub_vel.publish(Twist())

    def on_publish_tick(self):
        now = time.monotonic()
        publish_twist = False
        lin_val = 0.0
        ang_val = 0.0

        with self.lock:
            if self.esp_connected and (now - self.last_rx_time) > 2.5:
                self.esp_connected = False

            moving = (self.linear_dir != 0.0 or self.angular_dir != 0.0)
            if moving:
                if self.hold_mode and (now - self.last_key_time) > HOLD_TIMEOUT_S:
                    # Se solto la flecha -> auto-parada
                    self.linear_dir = 0.0
                    self.angular_dir = 0.0
                    self.action_label = "PARADO"
                    self.sent_zero_after_timeout = True
                    publish_twist = True
                    lin_val = 0.0
                    ang_val = 0.0
                else:
                    # Refrescar /cmd_vel periodicamente para mantener vivo el watchdog de la ESP32
                    speed = self.speed_pct / 100.0
                    lin_val = self.linear_dir * speed
                    ang_val = self.angular_dir * speed
                    publish_twist = True

        if publish_twist:
            msg = Twist()
            msg.linear.x = float(lin_val)
            msg.angular.z = float(ang_val)
            self.pub_vel.publish(msg)

    def render_dashboard(self) -> str:
        with self.lock:
            conn_txt = "CONECTADA (recibiendo telemetria)" if self.esp_connected else "ESPERANDO A LA ESP32 / AGENTE..."
            mode_txt = "PULSACION (para al soltar flecha)" if self.hold_mode else "CRUCERO / FIJO (mantiene hasta Espacio)"
            speed = self.speed_pct
            action = self.action_label
            pwm_l, pwm_r = self.pwm_izq, self.pwm_der
            t_l, t_r = self.ticks_izq, self.ticks_der
            v_l, v_r = self.tps_izq, self.tps_der
            recent_logs = list(self.logs)

        lines = [
            "\x1b[H\x1b[J" + "=" * 74,
            "  CONTROL REMOTO 2 MOTORES N20 (micro-ROS + FreeRTOS) - ROS 2 /cmd_vel",
            "=" * 74,
            f"  Estado ESP32 : {conn_txt}",
            f"  Modo teclado : {mode_txt}",
            f"  Potencia     : {speed:3d}%   (usa '+' / '-' para ajustar)",
            f"  Orden actual : {action}",
            "-" * 74,
            "  Controles:",
            "    [Flecha Arriba / W]    Adelante       [Espacio] Parar (coast)",
            "    [Flecha Abajo  / S]    Atras          [B]       Freno activo",
            "    [Flecha Izq    / A]    Rotar Izq      [M]       Cambiar modo Pulsacion/Fijo",
            "    [Flecha Der    / D]    Rotar Der      [1] / [2] Invertir Motor 1 / Motor 2",
            "    [+ / -]                Velocidad      [Z]       Reset encoders   [Q] Salir",
            "-" * 74,
            "  Telemetria en vivo (/motores/telemetria) - Driver unico TB6612FNG_1:",
            f"    Canal A (N20_1 Izq - D25/D26/D27 | Enc D32/D33): PWM={pwm_l:+4d}% | Enc={t_l:8d} ticks ({v_l:+6d} t/s)",
            f"    Canal B (N20_2 Der - D18/D19/D23 | Enc D14/D15): PWM={pwm_r:+4d}% | Enc={t_r:8d} ticks ({v_r:+6d} t/s)",
            "-" * 74,
            "  Ultimos mensajes de la ESP32 (/prueba/log):",
        ]
        if not recent_logs:
            lines.append("    (sin mensajes aun)")
        else:
            for entry in recent_logs:
                lines.append(f"    {entry}")
        lines.append("=" * 74)
        return "\r\n".join(lines) + "\r\n"


def read_key(fd: int, timeout_s: float = 0.08) -> str:
    rlist, _, _ = select.select([fd], [], [], timeout_s)
    if not rlist:
        return ""

    ch1 = os.read(fd, 1)
    if not ch1:
        return ""

    if ch1 == b"\x1b":
        # Posible secuencia ANSI de flechas: ESC [ A/B/C/D o ESC O A/B/C/D
        r2, _, _ = select.select([fd], [], [], 0.02)
        if r2:
            ch2 = os.read(fd, 1)
            if ch2 in (b"[", b"O"):
                r3, _, _ = select.select([fd], [], [], 0.02)
                if r3:
                    ch3 = os.read(fd, 1)
                    if ch3 == b"A":
                        return "UP"
                    if ch3 == b"B":
                        return "DOWN"
                    if ch3 == b"C":
                        return "RIGHT"
                    if ch3 == b"D":
                        return "LEFT"
        return "ESC"

    try:
        return ch1.decode("utf-8", errors="ignore")
    except Exception:
        return ""


def main(args=None):
    if not sys.stdin.isatty():
        print("Error: Ejecuta este programa directamente en una terminal interactiva (TTY).")
        sys.exit(1)

    rclpy.init(args=args)
    node = TeleopMotoresNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    last_draw = 0.0

    try:
        tty.setraw(fd)
        while rclpy.ok():
            now = time.monotonic()
            if (now - last_draw) >= 0.10:
                sys.stdout.write(node.render_dashboard())
                sys.stdout.flush()
                last_draw = now

            key = read_key(fd, timeout_s=0.05)
            if not key:
                continue

            if key in ("\x03", "q", "Q"):  # Ctrl+C o Q
                node.stop_motors(brake=False)
                break
            elif key in ("UP", "w", "W"):
                node.set_motion(+1.0, 0.0, "ADELANTE (↑)")
            elif key in ("DOWN", "s", "S"):
                node.set_motion(-1.0, 0.0, "ATRAS (↓)")
            elif key in ("LEFT", "a", "A"):
                node.set_motion(0.0, +1.0, "ROTAR IZQUIERDA (←)")
            elif key in ("RIGHT", "d", "D"):
                node.set_motion(0.0, -1.0, "ROTAR DERECHA (→)")
            elif key == " ":
                node.stop_motors(brake=False)
            elif key in ("b", "B"):
                node.stop_motors(brake=True)
            elif key in ("+", "=", "]"):
                node.change_speed(+10)
            elif key in ("-", "_", "["):
                node.change_speed(-10)
            elif key in ("m", "M"):
                node.toggle_mode()
            elif key == "1":
                node.send_aux_cmd("inv1")
            elif key == "2":
                node.send_aux_cmd("inv2")
            elif key in ("z", "Z"):
                node.send_aux_cmd("zero")

            # Redibujar al instante tras pulsar una tecla
            sys.stdout.write(node.render_dashboard())
            sys.stdout.flush()
            last_draw = time.monotonic()

    except (KeyboardInterrupt, ExternalShutdownException):
        node.stop_motors(brake=False)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        print("\nParando motores y cerrando control remoto ROS 2...")
        try:
            node.stop_motors(brake=False)
            time.sleep(0.05)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
