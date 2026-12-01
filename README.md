# Kontrol--Mixer (ESP32 DC Motor PID Speed Controller)

Closed-loop DC motor speed control system built on **ESP32** and **FreeRTOS**, featuring a 50 Hz PID controller, 4x quadrature Hall encoder feedback, safe direction reversal, 4-digit 7-segment display with physical buttons, UART CLI, persistent NVS storage, and a real-time WiFi WebSocket dashboard with step-response analysis.

---

## Features

- **Real-Time PID Control (50 Hz / 20 ms)**
  - Low-pass filtered RPM measurement (`RPM_ALPHA = 0.3`).
  - Derivative-on-measurement (`D = -Kd * d(RPM)/dt`) to avoid derivative kick on setpoint changes.
  - Conditional-integration anti-windup clamped to `[0, maxPwm]` (10-bit PWM at 5 kHz, `0..1023`).
- **4x Quadrature Encoder Decoding**
  - Fast `IRAM_ATTR` interrupt handler reading `GPIO_IN_REG` directly with a 16-state lookup table (`QDEC`).
- **Safe Direction Reversal**
  - Triggerable via the Web Dashboard, `DIR` CLI command, or an optional physical button (`GPIO36`).
  - Automatically cuts PWM to `0` and waits for the motor to stop (`400 ms` minimum, up to `3000 ms` timeout or `RPM < 3`) before toggling L298N `IN1`/`IN2`. Direction always resets to Forward on reboot.
- **On-Device Interface (7-Segment + Push Buttons)**
  - Direct GPIO multiplexed 4-digit 7-segment display (configurable for Common Cathode/Anode and with/without digit driver transistors).
  - Edit `SP`, `KP`, `KI`, and `KD` directly on hardware, or cycle built-in PID demo presets.
- **Real-Time WiFi Web Dashboard & WebSockets**
  - Embedded web UI (`http://<ip>` or `http://motorpid.local`) streaming telemetry at 5 Hz over WebSocket port `81`.
  - Live 30-second RPM vs. Setpoint chart, dark/light theme toggle, quick setpoint presets, PID tuning inputs, demo variant buttons, automatic step-response analyzer (rise time to 90%, overshoot %, ±5% settling time, steady-state error), FreeRTOS stats, and CSV export.
  - Automatic Access Point fallback (`MotorPID-Setup` / `motorpid123`) with a `/wifi` setup page.
- **Persistent Configuration (NVS)**
  - Saves PID gains, setpoint, `MAXPWM`, encoder `CPR`, and WiFi credentials to ESP32 flash (`Preferences`) with CRC-32 validation and a 2-second debounced auto-save.
- **Multi-Core FreeRTOS Architecture**
  - Time-critical control, encoder/button handling, display multiplexing, UART, and NVS persistence pinned to **Core 1**; WiFi, HTTP server, and WebSockets isolated on **Core 0**.

---

## Project Structure

```text
Kontrol--Mixer/
├── README.md
├── motor_pid_esp32.ino            # Arduino IDE sketch
└── src/
    └── platformio/                # Standalone PlatformIO project
        ├── .gitignore
        ├── platformio.ini         # ESP32 board, monitor & library config
        └── src/
            └── main.cpp           # PlatformIO C++ entry point
```

Both `motor_pid_esp32.ino` and `src/platformio/src/main.cpp` contain the same firmware and support both Arduino-ESP32 v2.x and v3.x LEDC PWM APIs.

---

## Hardware & Wiring

### Bill of Materials

- **MCU**: ESP32 DevKit V1 (30-pin)
- **Motor Driver**: L298N (remove the `ENA` jumper to enable PWM speed control)
- **Motor**: JGA25-370 12V DC gearmotor with Hall-effect quadrature encoder
- **Display**: 4-digit 12-pin 7-segment LED display (default: Common Cathode, direct GPIO without transistors)
- **Buttons**: 3 push buttons (`MODE`, `UP`, `DOWN`) + 1 optional direction button (`DIR`) with **external 10 kΩ pull-up resistors to 3.3V**

> **Important Note on Pull-Up Resistors:** `GPIO34`, `GPIO35`, `GPIO36 (VP)`, and `GPIO39 (VN)` on ESP32 are input-only pins and **do not have internal pull-up resistors**. Connect an external 10 kΩ pull-up resistor to `3V3` on each button pin (buttons are active-LOW to `GND`).

### Pinout

#### Motor Driver (L298N) & Encoder

| Signal | ESP32 GPIO | Notes |
| :--- | :---: | :--- |
| `PIN_ENA` | `2` | L298N `ENA` PWM (5 kHz, 10-bit); remove `ENA` jumper |
| `PIN_IN1` | `26` | L298N `IN1` |
| `PIN_IN2` | `27` | L298N `IN2` |
| `PIN_ENC_A` | `18` | Hall encoder channel A (`INPUT_PULLUP`, yellow wire) |
| `PIN_ENC_B` | `19` | Hall encoder channel B (`INPUT_PULLUP`, green wire) |

#### Push Buttons (Active-LOW)

| Button | ESP32 GPIO | Notes |
| :--- | :---: | :--- |
| `PIN_BTN_MODE` | `34` | External 10 kΩ pull-up to `3V3` |
| `PIN_BTN_UP` | `35` | External 10 kΩ pull-up to `3V3` |
| `PIN_BTN_DOWN` | `39` (`VN`) | External 10 kΩ pull-up to `3V3` |
| `PIN_BTN_DIR` | `36` (`VP`) | Optional (`#define USE_DIR_BUTTON 1`); external 10 kΩ pull-up to `3V3` |

#### 4-Digit 7-Segment Display

| Segment / Digit | ESP32 GPIO |
| :--- | :---: |
| Segments `A, B, C, D, E, F, G, DP` | `22, 5, 14, 4, 15, 21, 32, 13` |
| Digits `DIG1, DIG2, DIG3, DIG4` | `23, 17, 16, 33` |

To change display polarity or use digit-driver transistors, edit these macros near the top of the firmware:

```cpp
#define COMMON_ANODE   0   // 0 = common cathode, 1 = common anode
#define USE_TRANSISTOR 0   // 0 = direct GPIO, 1 = via transistor
```

---

## Getting Started

### Option 1: PlatformIO (Recommended)

A standalone PlatformIO project is provided in `src/platformio/`.

1. **Using VS Code + PlatformIO IDE:**
   - Open the `src/platformio` folder in VS Code.
   - Dependencies (`links2004/WebSockets`) are installed automatically via `platformio.ini`.
   - Click **Build**, **Upload**, and **Serial Monitor** (115200 baud).

2. **Using PlatformIO CLI:**
   ```bash
   cd src/platformio
   pio run -t upload
   pio device monitor
   ```

> If your board requires the explicit DOIT DevKit V1 definition, switch `board = esp32dev` to `board = esp32doit-devkit-v1` in `src/platformio/platformio.ini`.

### Option 2: Arduino IDE

1. Open `motor_pid_esp32.ino` in Arduino IDE.
2. Install the **ESP32** board package via Boards Manager and select **ESP32 Dev Module** (or **DOIT ESP32 DEVKIT V1**).
3. Install **`WebSockets`** by **Markus Sattler** (`WebSocketsServer.h`) from the Library Manager.
4. Upload to the ESP32 and open the Serial Monitor at **115200 baud** (with newline / carriage return enabled).

---

## FreeRTOS Task Architecture

| Task | Function | Core | Priority | Stack (bytes) | Responsibility |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `PID` | `taskPID` | 1 | 5 | 4096 | 20 ms deterministic PID loop, RPM filtering, safe direction switching |
| `BTN` | `taskButton` | 1 | 4 | 3072 | Interrupt-woken button debouncing (30 ms), short/long press & auto-repeat |
| `DISP` | `taskDisplay` | 1 | 3 | 3072 | 2 ms 7-segment digit multiplexing (100 ms display content refresh) |
| `UART` | `taskUART` | 1 | 2 | 4096 | 115200 baud CLI command parser & raw button monitor (`BTNMON`) |
| `CFG` | `taskConfig` | 1 | 1 | 4096 | Debounced NVS flash writes (`SAVE_DELAY_MS = 2000`) & scheduled reboot |
| `WEB` | `taskWeb` | 0 | 1 | 8192 | WiFi STA/AP setup, mDNS, HTTP server (port 80), WebSocket telemetry (port 81) |

---

## Usage

### 1. Physical Buttons & 7-Segment Display

- **RUN Mode (default):**
  - Display shows current motor speed in **RPM**.
  - **UP / DOWN**: Cycle through PID demo variants `1..4` (briefly displays `A  1` .. `A  4`).
  - **DIR** (if enabled): Reverses rotation direction safely (briefly displays `d  F` for Forward or `d  r` for Reverse).
  - **Short-press MODE**: Enter **EDIT Mode**.
- **EDIT Mode:**
  - **Short-press MODE**: Cycle parameter `SP` → `P` (`KP`) → `I` (`KI`) → `d` (`KD`).
  - **UP / DOWN**: Increment/decrement selected parameter (step sizes: `SP: 1`, `KP: 0.1`, `KI: 0.5`, `KD: 0.01`). Hold for `> 500 ms` to auto-repeat every `80 ms`.
  - **Long-press MODE (≥ 1.5 s)**: Exit EDIT Mode and save immediately to NVS flash.
  - Automatically returns to RUN Mode after `15 s` of inactivity.
- **WiFi Factory Reset on Boot:**
  - Hold **MODE** while powering on or pressing Reset to clear saved WiFi credentials and boot into Access Point mode.

### 2. WiFi & Web Dashboard

1. On first boot (or if the saved WiFi network cannot be reached within `15 s`), the ESP32 starts an Access Point:
   - **SSID:** `MotorPID-Setup`
   - **Password:** `motorpid123`
   - **Dashboard URL:** `http://192.168.4.1`
2. Open `http://192.168.4.1/wifi` (or use UART `SSID` / `PASS` commands) to connect the ESP32 to your local WiFi network.
3. Once connected in Station (STA) mode, open the assigned IP printed on Serial or browse to `http://motorpid.local`.

### 3. UART & WebSocket CLI Commands

All commands work identically over UART (`115200` baud, press Enter) and via WebSocket text messages.

| Command | Description |
| :--- | :--- |
| `HELP` | List all available commands |
| `GET` | Print current `SP`, `KP`, `KI`, `KD`, `MAXPWM`, `CPR`, `SSID`, `RPM`, and `PWM` |
| `SET <PARAM> <value>` | Set a parameter: `SP` (`0..300`), `KP` (`0..100`), `KI` (`0..500`), `KD` (`0..10`), `MAXPWM` (`0..1023`), `CPR` (`1..60000`) |
| `SAVE` | Immediately save current configuration to NVS flash |
| `DEFAULT` | Reset PID/motor parameters to defaults (`SP=0`, `KP=4`, `KI=15`, `KD=0`, `MAXPWM=1023`, `CPR=1980`) while keeping WiFi credentials |
| `SSID <name>` | Set WiFi SSID (`1..32` chars); follow with `SAVE` and `RESTART` |
| `PASS <password>` | Set WiFi password (`8..64` chars, or empty for open networks) |
| `WIFICLEAR` | Clear WiFi credentials, save, and restart into AP mode |
| `RESTART` | Save pending changes and reboot ESP32 |
| `DIR [FWD\|REV]` | Toggle motor direction, or set explicitly (`FWD`/`F`/`MAJU`, `REV`/`R`/`MUNDUR`) |
| `VAR [1..4]` | List PID demo variants (no arg) or apply variant `1..4` (does not auto-save or alter `SP`) |
| `OPEN <0..1023>\|OFF` | Bypass PID with a fixed open-loop PWM duty cycle, or `OPEN OFF` to resume PID |
| `ENC` | Read cumulative quadrature encoder tick count (`encTotal`) |
| `ENCZERO` | Reset cumulative encoder tick count to `0` |
| `BTNMON` | Toggle raw button state logging on Serial (every `300 ms`) |
| `STATS` | Print PID loop period, max jitter (µs), FreeRTOS stack high-water marks, free heap, uptime, and WiFi IP |

### 4. Built-in PID Demo Variants

Editable in the `VARIANTS` table in the source code:

| Variant | Name | `Kp` | `Ki` | `Kd` | Expected Behavior |
| :---: | :--- | :---: | :---: | :---: | :--- |
| `1` | `P saja` | `4.0` | `0.0` | `0.00` | Visible steady-state error |
| `2` | `PI` | `4.0` | `15.0` | `0.00` | Eliminates steady-state error |
| `3` | `Gain besar` | `20.0` | `60.0` | `0.00` | Overshoot / oscillation |
| `4` | `PID + D` | `20.0` | `60.0` | `0.05` | Derivative term damps oscillation |

### 5. Encoder CPR Calibration

The default `CPR` is `1980` (`11 PPR × 4 quadrature × ~45 gear ratio`). To calibrate for your specific gearmotor:

1. Ensure the motor is stopped (`SET SP 0`).
2. Send `ENCZERO`.
3. Manually rotate the **output shaft** exactly **1 full revolution** (360°).
4. Send `ENC` and note the absolute tick count.
5. Save the calibrated value:
   ```text
   SET CPR <measured_ticks>
   SAVE
   ```
