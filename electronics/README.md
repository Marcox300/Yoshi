# Electronics

Electronic design and wiring for the robot, divided into the breadboard prototyping setup and the schematic/PCB design.

## Structure

- `fritzing/`: Breadboard wiring diagram (`montaje_fritzing.fzz`, with all custom parts embedded).
- `kicad/`: Schematic and PCB project (`Montaje.kicad_pro`, `.kicad_sch`, `.kicad_pcb`).
- `prueba_electronica/`: ESP-IDF project for the active electronics tests.
- `pruebas_realizadas/`: archived copy of the test project, preserved as it was during repository reorganization.

![Breadboard Wiring Diagram](fritzing/montaje_fritzing.png)

## ESP32 Pinout

| Component | Signal / Function | ESP32 Pin |
| :--- | :--- | :--- |
| **`TB6612FNG_1` (N20 izquierdo - Canal A)** | `PWMA` / `AIN1` / `AIN2` | `D21` / `D26` / `D27` |
| **`TB6612FNG_1` (N20 derecho - Canal B)** | `PWMB` / `BIN1` / `BIN2` | `D18` / `D19` / `D23` |
| **Encoders N20 izquierdo / derecho** | `A` / `B` | `D34` / `D33` ; `D14` / `D15` |
| **`TB6612FNG_2` (JGA25-370 cabrestante, Canal A)** | `PWMA` / `AIN1` / `AIN2` | `D4` / `D5` / `D2` |
| **Encoder JGA25-370** | `A` / `B` | `VP (GPIO36)` / `VN (GPIO39)` |
| **`SG90` Servo** | PWM Signal | `D13` |
| **I2C Bus (`VL53L0X` ×2 & `GY-85`)** | `SDA` / `SCL` | `D32` / `D22` |
| **`VL53L0X` Sensors (Boot Control)** | `XSHUT` (Sensor 1 / Sensor 2) | `RX2` (`GPIO16`) / `TX2` (`GPIO17`) |
| **`KW10` (`KW12-3`) Microswitch** | Limit switch signal | Sin asignar por ahora |
| **Status LED** | Digital output (with 330 Ω resistor) | `D12` |
| **Start / stop button** | On-board `BOOT` button | `GPIO0` |

*(This table follows `prueba_electronica/tests/dos_motores_uros_main.c`; the firmware uses the same assignments for the tested components. The final de carrera has no GPIO assigned in the firmware for now. The KiCad board has different connections, including `N20_1` `PWMA` on `D25` and the latch switch on `D35`.)*

## Power Architecture (3 Voltage Rails)

The circuit separates power into **3 independent rails** to isolate motor power from control electronics, preventing voltage drops and protecting the breadboard tracks:

1. **Power Rail — `VBAT` (6V nominal):**
   - **Source:** 6V 2400 mAh NiMH battery (routed through a fuse and the main power switch).
   - **Distribution:** Routed via **external screw terminals/blocks** (both `VBAT` and power `GND`) off the breadboard to safely handle high current spikes.
   - **Powers:** `VM` pins on both motor drivers (`TB6612FNG_1` and `TB6612FNG_2`) and the input of the 5V regulator.
   - *Note:* The power `GND` of the drivers connects from their right-side `GND` pin directly to the external ground terminal (leaving the left-side `GND` disconnected on the breadboard to avoid ground loops and keep motor return currents off the breadboard).

2. **Regulated Rail — `5V`:**
   - **Source:** DC-DC regulator output (Mini360 in the diagram; a **5V 2A Buck-Boost** regulator is recommended for the physical build to maintain a stable 5V as the NiMH battery voltage drops).
   - **Distribution:** Upper red rail of the breadboard.
   - **Powers:** ESP32 (`VIN` pin) and the `SG90` servo.

3. **Logic Rail — `3.3V`:**
   - **Source:** Internal ESP32 voltage regulator (`3V3` pin).
   - **Distribution:** Lower red rail of the breadboard.
   - **Powers:** All low-power logic electronics: `VCC` and `STBY` pins on both `TB6612FNG` drivers, I2C sensors (`VL53L0X` ×2 and `GY-85`), motor encoders, the limit switch pull-up resistor, and the system power-on LED.

## Switches

- **Main Power Switch (`switch`):** Placed in series at the battery output (next to the fuse), before the `VBAT` terminal block. Completely disconnects power to the robot. **Must remain OFF whenever the ESP32 is connected to a computer via USB.**
- **Latch Microswitch (`KW10` / `KW12-3`):** The firmware does not assign or read a GPIO for this switch yet. The mechanism starts in the loaded state; wire the switch only after its pin is selected.

## Optional Parallel Bridging on `TB6612FNG_2` (Winch)

The second driver (`TB6612FNG_2`) exclusively controls the winch motor (`JGA25-370`) and is initially wired using only **Channel A**.

If overheating or thermal shutdown occurs during real load testing, **Channels A and B can be wired in parallel** to split the current load evenly across both H-bridges while keeping the same 3 control pins from the ESP32:

- **Control (left side):** Bridge `AIN1 ↔ BIN1`, `AIN2 ↔ BIN2`, and `PWMA ↔ PWMB`.
- **Motor outputs (right side):** Bridge `A1 ↔ B1` and `A2 ↔ B2` *(strictly matching `1` to `1` and `2` to `2` according to the physical board's silkscreen to avoid short circuits)*.

## Note on ToF Sensors (`VL53L0X`)

Both `VL53L0X` sensors share the same I2C bus (`SDA=GPIO25`, `SCL=GPIO22`) and come with the **same default I2C address (`0x29`)**, which causes an address collision if both boot simultaneously.

To prevent this, their **`XSHUT`** pins are connected to **`RX2` (`GPIO16`)** and **`TX2` (`GPIO17`)**. The firmware initialization must follow this sequence:

1. Pull both `XSHUT` pins **`LOW`** to keep both sensors in shutdown.
2. Pull the left sensor `XSHUT` (`GPIO16`) **`HIGH`**, initialize it, and assign address `0x30`.
3. Pull the right sensor `XSHUT` (`GPIO17`) **`HIGH`**, initialize it, and assign address `0x31`.

## ESP-IDF Motor and Sensor Test

The flashable entry point is `prueba_electronica/main/main.c`. It controls the three DC motors and SG90, reads both VL53L0X sensors and the GY-85 (ADXL345, ITG-3205 and HMC/QMC5883 magnetometer), and publishes motor telemetry on `/motores/telemetria`. Sensor readings are sent in the existing `/prueba/log` (`std_msgs/msg/String`) topic with the `SENSORES|...` prefix.

From an ESP-IDF terminal, build and flash with:

```bash
cd electronics/prueba_electronica
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Replace `/dev/ttyUSB0` with the ESP32 serial port. Run `pc_control_motores.py` from a ROS 2 terminal on the computer to see the live readings and control the motors.

## Pre-Power Precautions

1. Adjust and verify the **5V** output of the regulator with a multimeter before connecting the ESP32 and servo.
2. Ensure the main power switch is **OFF** before plugging in the USB cable.
