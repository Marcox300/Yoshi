# Electronics

Electronic design and wiring for the robot, divided into the breadboard prototyping setup and the schematic/PCB design.

## Structure

- `fritzing/`: Breadboard wiring diagram (`montaje_fritzing.fzz`, with all custom parts embedded).
- `kicad/`: Schematic and PCB project (`Montaje.kicad_pro`, `.kicad_sch`, `.kicad_pcb`).

![Breadboard Wiring Diagram](fritzing/montaje_fritzing.png)

## ESP32 Pinout

| Component | Signal / Function | ESP32 Pin |
| :--- | :--- | :--- |
| **`TB6612FNG_1` (`N20_1` Motor - Channel A)** | `PWMA` / `AIN1` / `AIN2` | `D14` / `D26` / `D27` |
| **`TB6612FNG_1` (`N20_2` Motor - Channel B)** | `PWMB` / `BIN1` / `BIN2` | `D18` / `D19` / `D23` |
| **`TB6612FNG_2` (`JGA25-370` Winch - Channel A)** | `PWMA` / `AIN1` / `AIN2` | `D4` / `D5` / `D2` |
| **Encoder `N20_1`** | Phase A / B | `D32` / `D33` |
| **Encoder `N20_2`** | Phase A / B (`D35` needs an external 4.7 kΩ pull-up to 3.3 V) | `D35` / `D15` |
| **Encoder `JGA25-370`** | Phase A / B (input only, no internal pull-up) | `D36` (`VP`) / `D39` (`VN`) |
| **`SG90` Servo** | PWM Signal | `D13` |
| **I2C Bus (`VL53L0X` ×2 & `MPU6050`)** | `SDA` / `SCL` | `D21` / `D22` |
| **`VL53L0X` Sensors (Boot Control)** | `XSHUT` (Sensor 1 / Sensor 2) | `RX2` (`GPIO16`) / `TX2` (`GPIO17`) |
| **`KW10` (`KW12-3`) Microswitch** | Limit switch signal (input only) | `D34` |
| **Status LED** | Digital output (with 330 Ω resistor) | `D12` |
| **Start / stop button** | On-board `BOOT` button | `GPIO0` |

*(This table matches `scaler_firmware/include/scaler/config.hpp`. The KiCad board still has `N20_1` `PWMA` on `D25`, `N20_2` encoder phase A on `D14` and the latch switch on `D35`.)*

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
   - **Powers:** All low-power logic electronics: `VCC` and `STBY` pins on both `TB6612FNG` drivers, I2C sensors (`VL53L0X` ×2 and `MPU6050`), motor encoders, the limit switch pull-up resistor, and the system power-on LED.

## Switches

- **Main Power Switch (`switch`):** Placed in series at the battery output (next to the fuse), before the `VBAT` terminal block. Completely disconnects power to the robot. **Must remain OFF whenever the ESP32 is connected to a computer via USB.**
- **Latch Microswitch (`KW10` / `KW12-3`):** Acts as a limit switch to detect the state of the jumping mechanism's latch. Connected to ESP32 pin `D34` with an external `4.7 kΩ` pull-up resistor (since `D34` is input-only and lacks an internal pull-up) and a `100 nF` capacitor to ground for hardware debouncing.

## Optional Parallel Bridging on `TB6612FNG_2` (Winch)

The second driver (`TB6612FNG_2`) exclusively controls the winch motor (`JGA25-370`) and is initially wired using only **Channel A**.

If overheating or thermal shutdown occurs during real load testing, **Channels A and B can be wired in parallel** to split the current load evenly across both H-bridges while keeping the same 3 control pins from the ESP32:

- **Control (left side):** Bridge `AIN1 ↔ BIN1`, `AIN2 ↔ BIN2`, and `PWMA ↔ PWMB`.
- **Motor outputs (right side):** Bridge `A1 ↔ B1` and `A2 ↔ B2` *(strictly matching `1` to `1` and `2` to `2` according to the physical board's silkscreen to avoid short circuits)*.

## Note on ToF Sensors (`VL53L0X`)

Both `VL53L0X` sensors share the same I2C bus (`D21`/`D22`) and come with the **same default I2C address (`0x29`)**, which causes an address collision if both boot simultaneously.

To prevent this, their **`XSHUT`** pins are connected to **`RX2` (`GPIO16`)** and **`TX2` (`GPIO17`)**. The firmware initialization must follow this sequence:

1. Pull both `XSHUT` pins **`LOW`** to keep both sensors in shutdown.
2. Pull **Sensor 1** `XSHUT` **`HIGH`**, initialize it, and assign a new I2C address via software (e.g., `0x30`).
3. Pull **Sensor 2** `XSHUT` **`HIGH`** and initialize it (it can remain at `0x29` or be reassigned to `0x31`).

## Pre-Power Precautions

1. Adjust and verify the **5V** output of the regulator with a multimeter before connecting the ESP32 and servo.
2. Ensure the main power switch is **OFF** before plugging in the USB cable.