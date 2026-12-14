# CSEN 605 — Controlled Remote Car (DE10-Lite FPGA)

Complete VHDL design, ModelSim testbench, Quartus Prime Lite project (with verified DE10-Lite pin assignments), and optional ESP32-CAM Wi-Fi remote sketch for **Project I: Controlled Remote Car**, matching the wiring blueprint in `dsd.pdf`.

---

## Project Structure

- `vhdl/car_pkg.vhd` — Shared types (`cmd_t`, `sys_state_t`) and active-LOW 7-segment encodings.
- `vhdl/input_synchronizer.vhd` — 2-FF synchronizers for switches, IR sensors, and ESP32 GPIO lines.
- `vhdl/command_decoder.vhd` — Manual switch decoder (with strict conflict detection + Stop override) & 3-bit ESP32-CAM decoder (with latched Police Mode toggle).
- `vhdl/car_controller_fsm.vhd` — Structured priority FSM (`OFF > OBSTACLE > POLICE > NORMAL`) and per-direction obstacle blocking.
- `vhdl/motor_driver.vhd` — L298N `IN1..IN4` truth table matching `blueprint new.pdf` (with Left & Right reversed to match opposite-side motor wiring).
- `vhdl/warning_generator.vhd` — Digital timing logic for alternating Red/Blue police LEDs, obstacle warning beep, and police siren (supports both active & passive 5V buzzers).
- `vhdl/seven_seg_driver.vhd` — DE10-Lite `HEX5..HEX0` status & direction display driver.
- `vhdl/remote_car_top.vhd` — Top-level DE10-Lite structural integration.
- `sim/tb_remote_car.vhd` & `sim/run_sim.do` — Self-checking ModelSim testbench and waveform script.
- `quartus/remote_car.qpf`, `remote_car.qsf`, `remote_car.sdc` — Ready-to-compile Quartus Prime Lite 25.1 project.
- `esp32/esp32_cam_remote/esp32_cam_remote.ino` — Optional ESP32-CAM Wi-Fi Access Point phone controller.

---

## DE10-Lite Controls & Indicators

### Switches & Pushbutton
| Control | Pin | Function |
|---|---|---|
| `SW[9]` | `PIN_F15` | **System ON/OFF** (`1` = ON, `0` = OFF — highest priority) |
| `SW[8]` | `PIN_B14` | **Police / Emergency Mode** (`1` = ON, `0` = OFF) |
| `SW[7]` | `PIN_A14` | **Control Source** (`0` = DE10-Lite switches `SW[4:0]`, `1` = ESP32-CAM remote) |
| `SW[6]` | `PIN_A13` | **Buzzer Mode** (`0` = Active 5V buzzer [default], `1` = Passive buzzer two-tone) |
| `SW[4]` | `PIN_A12` | **Stop (`S`)** — overrides `SW[3:0]` |
| `SW[3]` | `PIN_C12` | **Right (`R`)** |
| `SW[2]` | `PIN_D12` | **Left (`L`)** |
| `SW[1]` | `PIN_C11` | **Backward (`B`)** |
| `SW[0]` | `PIN_C10` | **Forward (`F`)** |
| `KEY[0]` | `PIN_B8` | **Reset** (active-LOW) |

> **Conflicting inputs rule:** If more than one direction switch (`SW[3:0]`) is ON at the same time, the car stops immediately and `LEDR[5]` lights up.

### 7-Segment Display (`HEX5..HEX0`)
| Operating Condition | Display (`HEX5..HEX0`) |
|---|---|
| System OFF | `OFF   ` |
| Normal Driving | `     F` / `     b` / `     L` / `     r` / `     S` |
| Police Mode Driving | `POL  F` / `POL  b` / `POL  L` / `POL  r` / `POL  S` |
| Obstacle Blocked (Normal) | `ObSt S` |
| Obstacle Blocked (Police armed) | `ObStPS` |

### Onboard Diagnostic LEDs (`LEDR[9:0]`)
- `LEDR[9]` = System ON
- `LEDR[8]` = Police Mode active
- `LEDR[7]` = Movement blocked by obstacle
- `LEDR[6]` = ESP32-CAM remote mode selected
- `LEDR[5]` = Switch command conflict detected
- `LEDR[4:0]` = Live IR obstacle sensors (`Back2`, `Right`, `Left`, `Back1`, `Front`)

---

## External GPIO Header (JP1) Pin Mapping (`dsd.pdf`)

| Blueprint Signal | DE10-Lite GPIO | FPGA Pin | Direction | Notes |
|---|---|---|---|---|
| L298N `IN1` | `GPIO_0` | `PIN_V10` | OUT | `MOTOR_IN[0]` |
| L298N `IN2` | `GPIO_1` | `PIN_W10` | OUT | `MOTOR_IN[1]` |
| L298N `IN3` | `GPIO_2` | `PIN_V9` | OUT | `MOTOR_IN[2]` |
| L298N `IN4` | `GPIO_3` | `PIN_W9` | OUT | `MOTOR_IN[3]` |
| IR Back 1 *(flipped)* | `GPIO_4` | `PIN_V8` | IN | Active-LOW, internal weak pull-up ON |
| IR Front *(flipped)* | `GPIO_5` | `PIN_W8` | IN | Active-LOW, internal weak pull-up ON |
| IR Right *(flipped)* | `GPIO_6` | `PIN_V7` | IN | Active-LOW, internal weak pull-up ON |
| IR Left *(flipped)* | `GPIO_7` | `PIN_W7` | IN | Active-LOW, internal weak pull-up ON |
| IR Back 2 (spare) *(flipped)* | `GPIO_8` | `PIN_W6` | IN | Active-LOW, internal weak pull-up ON |
| Red Police LED | `GPIO_10` | `PIN_W5` | OUT | Via 220 ohm -> GND |
| Blue Police LED | `GPIO_11` | `PIN_AA15` | OUT | Via 220 ohm (or 2×220 ohm parallel = 110 ohm) -> GND |
| Yellow Obstacle LED | `GPIO_12` | `PIN_AA14` | OUT | Via 220 ohm -> GND |
| Buzzer (`+` direct) | `GPIO_13` | `PIN_W13` | OUT | Direct (`Buzzer - -> GND`), `CURRENT_STRENGTH_NEW = MAXIMUM CURRENT` in Quartus |
| ESP32 `IO12` (bit 0) | `GPIO_14` | `PIN_W12` | IN | NO pull-up (ESP32 boot strapping pin) |
| ESP32 `IO13` (bit 1) | `GPIO_15` | `PIN_AB13` | IN | `ESP32_CMD[1]` |
| ESP32 `IO14` (bit 2) | `GPIO_16` | `PIN_AB12` | IN | `ESP32_CMD[2]` |

---

## How to Run

### 1. ModelSim Simulation (for your demo video)
Open ModelSim and in the Transcript window run:
```tcl
cd C:/Users/dell/OneDrive/Desktop/DSD/sim
do run_sim.do
```
This compiles all VHDL files, opens the grouped waveform window, runs all 7 self-checking test scenarios, and zooms the waveform to fit.

### 2. Quartus Prime Lite (to program the DE10-Lite)
1. Open `C:\Users\dell\OneDrive\Desktop\DSD\quartus\remote_car.qpf` in Quartus Prime Lite.
2. Click **Processing → Start Compilation** (already verified to compile cleanly).
3. Open **Tools → Programmer**, select `USB-Blaster`, load `output_files/remote_car.sof`, and click **Start**.
