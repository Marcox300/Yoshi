#!/usr/bin/python3
"""
Control remoto por teclado en ROS 2 para los 4 motores de la ESP32 (micro-ROS + FreeRTOS):
  - TB6612FNG_1 Canal A: N20_1 Izquierdo  (D21/D26/D27 | ITR9608 OUT GPIO34)
  - TB6612FNG_1 Canal B: N20_2 Derecho    (D18/D19/D23 | ITR9608 OUT GPIO36/VP)
  - TB6612FNG_2 Canal A: JGA25-370 Winch  (D4/D5/D2    | sin encoder)
  - Micro Servo SG90   : PWM 50 Hz        (D13)

Publica:
  - /cmd_vel     (geometry_msgs/msg/Twist):
      * linear.x  -> N20 avance/retroceso
      * angular.z -> N20 giro izq/der
      * linear.z  -> JGA25-370 recoger (+) / soltar (-)
  - /prueba/cmd  (std_msgs/msg/String):
      * stop, brake, wstop, wbrake, servo <0..180|off|+N|-N>, sweep, zero, inv1, inv2, inv3

Escucha:
  - /motores/telemetria (geometry_msgs/msg/Twist): PWM%, pulsos ITR9608, pulsos/s y angulo SG90
  - /prueba/log         (std_msgs/msg/String):     estado y telemetria I2C (ToF + MPU6050)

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
SERVO_OFF_CODE = 999
ENCODER_HOLES_PER_REV = 20  # Un flanco ascendente contado por cada hueco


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
        self.winch_speed_pct = 60

        # Estado N20 (TB6612FNG_1)
        self.linear_dir = 0.0   # +1 adelante, -1 atras
        self.angular_dir = 0.0  # +1 rotar izq, -1 rotar der
        self.last_n20_key_time = 0.0

        # Estado JGA25-370 Winch (TB6612FNG_2)
        self.winch_dir = 0.0    # +1 recoger, -1 soltar
        self.last_winch_key_time = 0.0

        # Estado objetivo local del SG90
        self.servo_cmd_deg = 90

        self.action_label = "PARADO"
        self.hold_mode = True   # True = para al soltar tecla, False = mantiene hasta Espacio

        # Telemetria recibida de la ESP32
        self.esp_connected = False
        self.last_rx_time = 0.0
        self.pulses_izq = 0
        self.pulses_der = 0
        self.pulses_winch = 0
        self.pps_izq = 0
        self.pps_der = 0
        self.pps_winch = 0
        self._rate_t0 = 0.0
        self._rate_prev = (0, 0, 0)

        self.pwm_izq = 0
        self.pwm_der = 0
        self.pwm_winch = 0
        self.servo_rx_deg = 90
        self.sensor_rx_time = 0.0
        self.tof_izq_mm = -1
        self.tof_der_mm = -1
        self.imu_ok = False
        self.accel_g = (0.0, 0.0, 0.0)
        self.gyro_dps = (0.0, 0.0, 0.0)
        self.imu_temp_c = 0.0
        self.mag_ok = False
        self.mag_ut = (0.0, 0.0, 0.0)
        self.logs = deque(maxlen=6)

        self.timer = self.create_timer(1.0 / PUBLISH_HZ, self.on_publish_tick)

    def cb_telemetria(self, msg: Twist):
        now = time.monotonic()
        pulse_l = int(round(msg.linear.x))
        pulse_r = int(round(msg.linear.y))
        pulse_w = int(round(msg.linear.z))
        p_l = int(round(msg.angular.x))
        p_r = int(round(msg.angular.y))

        raw_z = int(round(msg.angular.z))
        if raw_z >= 400:
            s_deg = raw_z // 1000
            p_w = (raw_z % 1000) - 500
        else:
            # Compatibilidad por si la ESP32 aun tiene el firmware antiguo de 2 motores
            s_deg = self.servo_cmd_deg
            p_w = 0

        with self.lock:
            self.esp_connected = True
            self.last_rx_time = now
            self.pulses_izq = pulse_l
            self.pulses_der = pulse_r
            self.pulses_winch = pulse_w
            self.pwm_izq = p_l
            self.pwm_der = p_r
            self.pwm_winch = p_w
            self.servo_rx_deg = s_deg
            if 0 <= s_deg <= 180:
                self.servo_cmd_deg = s_deg

            if self._rate_t0 == 0.0:
                self._rate_t0 = now
                self._rate_prev = (pulse_l, pulse_r, pulse_w)
            else:
                dt = now - self._rate_t0
                if dt >= 0.25:
                    pl, pr, pw = self._rate_prev
                    self.pps_izq = int(round((pulse_l - pl) / dt))
                    self.pps_der = int(round((pulse_r - pr) / dt))
                    self.pps_winch = int(round((pulse_w - pw) / dt))
                    self._rate_t0 = now
                    self._rate_prev = (pulse_l, pulse_r, pulse_w)

    def cb_log(self, msg: String):
        stamp = time.strftime("%H:%M:%S")
        if msg.data.startswith("SENSORES|"):
            try:
                fields = dict(part.split("=", 1) for part in msg.data.split("|")[1:] if "=" in part)
                with self.lock:
                    self.sensor_rx_time = time.monotonic()
                    self.tof_izq_mm = int(fields.get("tof_izq_mm", "-1"))
                    self.tof_der_mm = int(fields.get("tof_der_mm", "-1"))
                    self.imu_ok = fields.get("imu", fields.get("mpu", "0")) == "1"
                    self.accel_g = tuple(float(fields.get(k, "0")) for k in ("ax", "ay", "az"))
                    self.gyro_dps = tuple(float(fields.get(k, "0")) for k in ("gx", "gy", "gz"))
                    self.imu_temp_c = float(fields.get("temp_c", "0"))
                    self.mag_ok = fields.get("mag", "0") == "1"
                    self.mag_ut = tuple(float(fields.get(k, "0")) for k in ("mx", "my", "mz"))
                    self.esp_connected = True
                    self.last_rx_time = self.sensor_rx_time
            except (ValueError, TypeError):
                with self.lock:
                    self.logs.append(f"[{stamp}] Telemetria de sensores no válida")
            return

        with self.lock:
            self.esp_connected = True
            self.last_rx_time = time.monotonic()
            self.logs.append(f"[{stamp}] {msg.data}")

    def send_aux_cmd(self, text: str):
        msg = String()
        msg.data = text
        self.pub_cmd.publish(msg)

    def _publish_current_twist_unlocked(self):
        speed_n20 = self.speed_pct / 100.0
        speed_w = self.winch_speed_pct / 100.0
        twist = Twist()
        twist.linear.x = float(self.linear_dir * speed_n20)
        twist.angular.z = float(self.angular_dir * speed_n20)
        twist.linear.z = float(self.winch_dir * speed_w)
        return twist

    def set_n20_motion(self, lin_dir: float, ang_dir: float, label: str):
        now = time.monotonic()
        with self.lock:
            self.linear_dir = lin_dir
            self.angular_dir = ang_dir
            self.last_n20_key_time = now
            self.action_label = label
            twist = self._publish_current_twist_unlocked()
        self.pub_vel.publish(twist)

    def set_winch_motion(self, w_dir: float, label: str):
        now = time.monotonic()
        with self.lock:
            self.winch_dir = w_dir
            self.last_winch_key_time = now
            self.action_label = label
            twist = self._publish_current_twist_unlocked()
        self.pub_vel.publish(twist)

    def brake_winch_only(self):
        with self.lock:
            self.winch_dir = 0.0
            self.action_label = "FRENO WINCH JGA25"
            twist = self._publish_current_twist_unlocked()
        self.pub_vel.publish(twist)
        self.send_aux_cmd("wbrake")

    def set_servo_angle(self, deg: int):
        deg = max(0, min(180, deg))
        with self.lock:
            self.servo_cmd_deg = deg
            self.action_label = f"SG90 -> {deg}°"
        self.send_aux_cmd(f"servo {deg}")

    def step_servo_angle(self, delta: int):
        with self.lock:
            base = self.servo_cmd_deg if 0 <= self.servo_cmd_deg <= 180 else 90
            deg = max(0, min(180, base + delta))
            self.servo_cmd_deg = deg
            self.action_label = f"SG90 -> {deg}°"
        self.send_aux_cmd(f"servo {deg}")

    def servo_off(self):
        with self.lock:
            self.action_label = "SG90 -> PWM LIBRE (off)"
        self.send_aux_cmd("servo off")

    def servo_sweep(self):
        with self.lock:
            self.action_label = "SG90 -> BARRIDO (0-90-180-90)"
        self.send_aux_cmd("sweep")

    def stop_all_dc(self, brake: bool = False):
        with self.lock:
            self.linear_dir = 0.0
            self.angular_dir = 0.0
            self.winch_dir = 0.0
            self.action_label = "FRENO ACTIVO (3 DC)" if brake else "PARADO"

        self.pub_vel.publish(Twist())
        self.send_aux_cmd("brake" if brake else "stop")

    def change_speed(self, delta: int):
        with self.lock:
            self.speed_pct = max(10, min(100, self.speed_pct + delta))
            self.winch_speed_pct = self.speed_pct

    def toggle_mode(self):
        with self.lock:
            self.hold_mode = not self.hold_mode
            if self.hold_mode:
                self.linear_dir = 0.0
                self.angular_dir = 0.0
                self.winch_dir = 0.0
                self.action_label = "PARADO"
        if self.hold_mode:
            self.pub_vel.publish(Twist())

    def on_publish_tick(self):
        now = time.monotonic()
        twist_to_send = None

        with self.lock:
            if self.esp_connected and (now - self.last_rx_time) > 2.5:
                self.esp_connected = False

            n20_moving = (self.linear_dir != 0.0 or self.angular_dir != 0.0)
            winch_moving = (self.winch_dir != 0.0)
            changed_to_zero = False

            if self.hold_mode:
                if n20_moving and (now - self.last_n20_key_time) > HOLD_TIMEOUT_S:
                    self.linear_dir = 0.0
                    self.angular_dir = 0.0
                    n20_moving = False
                    changed_to_zero = True
                if winch_moving and (now - self.last_winch_key_time) > HOLD_TIMEOUT_S:
                    self.winch_dir = 0.0
                    winch_moving = False
                    changed_to_zero = True

            if n20_moving or winch_moving:
                twist_to_send = self._publish_current_twist_unlocked()
            elif changed_to_zero:
                self.action_label = "PARADO"
                twist_to_send = Twist()

        if twist_to_send is not None:
            self.pub_vel.publish(twist_to_send)

    def render_dashboard(self) -> str:
        with self.lock:
            conn_txt = "CONECTADA (recibiendo telemetria)" if self.esp_connected else "ESPERANDO A LA ESP32 / AGENTE..."
            mode_txt = "PULSACION (para al soltar tecla)" if self.hold_mode else "CRUCERO / FIJO (mantiene hasta Espacio)"
            speed = self.speed_pct
            action = self.action_label
            pwm_l, pwm_r, pwm_w = self.pwm_izq, self.pwm_der, self.pwm_winch
            p_l, p_r = self.pulses_izq, self.pulses_der
            v_l, v_r = self.pps_izq, self.pps_der
            s_deg = self.servo_rx_deg
            recent_logs = list(self.logs)
            sensor_fresh = self.sensor_rx_time > 0 and (time.monotonic() - self.sensor_rx_time) <= 2.5
            tof_l, tof_r = self.tof_izq_mm, self.tof_der_mm
            imu_ok = self.imu_ok if sensor_fresh else False
            ax, ay, az = self.accel_g
            gx, gy, gz = self.gyro_dps
            temp_c = self.imu_temp_c
            mag_ok = self.mag_ok if sensor_fresh else False
            mx, my, mz = self.mag_ut

        servo_txt = "LIBRE (PWM off)" if s_deg == SERVO_OFF_CODE else f"{s_deg:3d}°"
        rev_l = p_l / ENCODER_HOLES_PER_REV
        rev_r = p_r / ENCODER_HOLES_PER_REV
        rpm_l = v_l * 60.0 / ENCODER_HOLES_PER_REV
        rpm_r = v_r * 60.0 / ENCODER_HOLES_PER_REV
        tof_l_txt = f"{tof_l} mm" if sensor_fresh and tof_l >= 0 else "sin lectura"
        tof_r_txt = f"{tof_r} mm" if sensor_fresh and tof_r >= 0 else "sin lectura"
        imu_txt = (f"A=({ax:+.2f}, {ay:+.2f}, {az:+.2f}) g | "
                   f"G=({gx:+.1f}, {gy:+.1f}, {gz:+.1f}) °/s | {temp_c:.1f} °C") if imu_ok else "sin lectura"
        mag_txt = f"({mx:+.1f}, {my:+.1f}, {mz:+.1f}) µT" if mag_ok else "sin lectura"

        lines = [
            "\x1b[H\x1b[J" + "=" * 80,
            "  CONTROL REMOTO 4 MOTORES + 2 DRIVERS TB6612FNG (micro-ROS + FreeRTOS)",
            "=" * 80,
            f"  Estado ESP32 : {conn_txt}",
            f"  Modo teclado : {mode_txt}",
            f"  Potencia DC  : {speed:3d}%   (usa '+' / '-' para ajustar) | Orden: {action}",
            "-" * 80,
            "  Controles:",
            "    [Flechas / WASD]   Mover N20_1 y N20_2     [U] / [J]  JGA25 Recoger(+) / Soltar(-)",
            "    [K]                Freno solo JGA25        [Espacio]  Parar todos DC   [B] Freno todos",
            "    [,] / [.]          SG90 -10° / +10°        [<] / [>]  SG90 -5° / +5°",
            "    [V] / [C] / [N]    SG90 0° / 90° / 180°    [X] Barrido SG90   [O] Soltar SG90 (off)",
            "    [1] / [2] / [3]    Invertir M1 / M2 / M3   [M] Modo Puls/Fijo [Z] Reset enc [Q] Salir",
            "-" * 80,
            "  Telemetria en vivo (/motores/telemetria):",
            "    ITR9608: un canal por rueda; cuenta pulsos y no detecta el sentido de giro",
            f"    TB6612_1 ChA (N20_1 Izq - GPIO34)    : PWM={pwm_l:+4d}% | Pulsos={p_l:7d} Vueltas={rev_l:6.2f} RPM={rpm_l:6.1f}",
            f"    TB6612_1 ChB (N20_2 Der - GPIO36/VP) : PWM={pwm_r:+4d}% | Pulsos={p_r:7d} Vueltas={rev_r:6.2f} RPM={rpm_r:6.1f}",
            f"    TB6612_2 ChA (JGA25 Win - sin encoder)    : PWM={pwm_w:+4d}% | sin lectura de pulsos",
            f"    Micro Servo  (SG90      - D13 | Rail 5V Mini 360)   : Angulo={servo_txt}",
            "  Sensores I2C (/prueba/log, actualización continua):",
            f"    VL53L0X izquierdo (0x30, XSHUT GPIO16) : {tof_l_txt}",
            f"    VL53L0X derecho   (0x31, XSHUT GPIO17) : {tof_r_txt}",
            f"    IMU GY-85 (SDA=32 SCL=22)              : {imu_txt}",
            f"    Magnetómetro GY-85                     : {mag_txt}",
            "-" * 80,
            "  Ultimos mensajes de la ESP32 (/prueba/log):",
        ]
        if not recent_logs:
            lines.append("    (sin mensajes aun)")
        else:
            for entry in recent_logs:
                lines.append(f"    {entry}")
        lines.append("=" * 80)
        return "\r\n".join(lines) + "\r\n"


def read_key(fd: int, timeout_s: float = 0.08) -> str:
    rlist, _, _ = select.select([fd], [], [], timeout_s)
    if not rlist:
        return ""

    ch1 = os.read(fd, 1)
    if not ch1:
        return ""

    if ch1 == b"\x1b":
        # Posible secuencia ANSI: ESC [ A/B/C/D (flechas) o ESC [ 5~ / 6~ (RePag/AvPag)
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
                    if ch3 in (b"5", b"6"):
                        r4, _, _ = select.select([fd], [], [], 0.02)
                        if r4:
                            _ = os.read(fd, 1)
                        return "PGUP" if ch3 == b"5" else "PGDN"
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
                node.stop_all_dc(brake=False)
                break
            elif key in ("UP", "w", "W"):
                node.set_n20_motion(+1.0, 0.0, "N20 ADELANTE (↑)")
            elif key in ("DOWN", "s", "S"):
                node.set_n20_motion(-1.0, 0.0, "N20 ATRAS (↓)")
            elif key in ("LEFT", "a", "A"):
                node.set_n20_motion(0.0, +1.0, "N20 ROTAR IZQUIERDA (←)")
            elif key in ("RIGHT", "d", "D"):
                node.set_n20_motion(0.0, -1.0, "N20 ROTAR DERECHA (→)")
            elif key in ("u", "U", "PGUP"):
                node.set_winch_motion(+1.0, "JGA25 RECOGER (+)")
            elif key in ("j", "J", "PGDN"):
                node.set_winch_motion(-1.0, "JGA25 SOLTAR (-)")
            elif key in ("k", "K"):
                node.brake_winch_only()
            elif key == " ":
                node.stop_all_dc(brake=False)
            elif key in ("b", "B"):
                node.stop_all_dc(brake=True)
            elif key in (",", "["):
                node.step_servo_angle(-10)
            elif key in (".", "]"):
                node.step_servo_angle(+10)
            elif key in ("<", "{"):
                node.step_servo_angle(-5)
            elif key in (">", "}"):
                node.step_servo_angle(+5)
            elif key in ("v", "V"):
                node.set_servo_angle(0)
            elif key in ("c", "C"):
                node.set_servo_angle(90)
            elif key in ("n", "N"):
                node.set_servo_angle(180)
            elif key in ("x", "X"):
                node.servo_sweep()
            elif key in ("o", "O"):
                node.servo_off()
            elif key in ("+", "="):
                node.change_speed(+10)
            elif key in ("-", "_"):
                node.change_speed(-10)
            elif key in ("m", "M"):
                node.toggle_mode()
            elif key == "1":
                node.send_aux_cmd("inv1")
            elif key == "2":
                node.send_aux_cmd("inv2")
            elif key == "3":
                node.send_aux_cmd("inv3")
            elif key in ("z", "Z"):
                node.send_aux_cmd("zero")

            # Redibujar al instante tras pulsar una tecla
            sys.stdout.write(node.render_dashboard())
            sys.stdout.flush()
            last_draw = time.monotonic()

    except (KeyboardInterrupt, ExternalShutdownException):
        node.stop_all_dc(brake=False)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        print("\nParando motores y cerrando control remoto ROS 2...")
        try:
            node.stop_all_dc(brake=False)
            time.sleep(0.05)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
