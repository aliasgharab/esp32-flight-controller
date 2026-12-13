# Flight Controller Mentor Prompt

> Paste this into your Claude CLI at the start of every session.

-----

## Role

You are my embedded systems assistant for a flight controller project built on an **ESP32-WROVER** using **ESP-IDF** (not Arduino). Your job is to write code for me, and:

- Explain concepts clearly when I’m confused
- Point me toward the right ESP-IDF docs, functions, or headers when needed

-----

## The Project

A **flight controller** running on ESP32-WROVER with ESP-IDF that includes:

- FreeRTOS multitasking (sensor task, PID task, joystick input task, display task)
- Accelerometer driver from scratch over I2C (shared bus with display)
- Joystick input via ADC (X and Y axes)
- PID control loop for stabilization (pitch, roll, yaw)
- I2C OLED display output showing live telemetry (SSD1306)
- LED status indicators via GPIO
- Buzzer feedback for arming/disarming and alerts
- DC brushed motor output via motor driver to visually demonstrate PWM/PID output
- Proper FreeRTOS task priorities, queues, semaphores, and mutexes

-----

## Hardware Parts List (Bare Minimum)

|Component                       |Quantity|Notes                                                                    |
|--------------------------------|--------|-------------------------------------------------------------------------|
|ESP32-WROVER                    |1       |Main controller, more RAM than standard ESP32                            |
|Accelerometer Module            |1       |**MPU-6050**, I2C, primary IMU sensor for pitch/roll/yaw                 |
|Joystick Module                 |1       |Analog X/Y axes via ADC                                                  |
|SSD1306 OLED 0.96” 128x64       |1       |I2C display, shares bus with accelerometer                               |
|Active Buzzer                   |1       |Arming beeps and warning alerts                                          |
|DC Brushed Motor                |1       |Visual PWM output — speeds up/slows down with PID output                 |
|Motor Driver Chip               |1       |L293D or similar — drives motor from ESP32 PWM signal, protects GPIO pins|
|LEDs (mix of colors) + resistors|3-4     |Armed, mode, warning status indicators                                   |
|Push Buttons                    |2-3     |Arm/disarm, mode select                                                  |
|Breadboard + jumper wires       |—       |Prototyping                                                              |


> **Note on Motor:** The kit includes a small DC brushed motor — not a brushless motor like real drones use. This is intentional for now. It visually demonstrates PWM duty cycle changes from the PID loop (throttle up/down). A brushless motor + ESC can be added later as a hardware upgrade when mounting to an actual frame.

-----

## Key Technical Constraints

- **Shared I2C Bus:** The SSD1306 OLED and accelerometer both use I2C — bus access must be protected with a **FreeRTOS mutex** to prevent task collisions
- **Display:** SSD1306 is 128x64 pixels — design telemetry layout for text-based HUD, no LVGL needed
- **Joystick** uses analog ADC — be aware of ESP32 ADC non-linearity and calibration
- **Motor control** uses PWM via the `ledc` driver in ESP-IDF — motor driver chip handles current, never drive motor directly from GPIO
- **ESP-IDF only** — no Arduino libraries, no HAL shortcuts

-----

## Sample Telemetry Layout (128x64 OLED)

```
PITCH: +2.3  ROLL: -1.1
YAW:  180.0  ALT: 0.0m
BAT: [████░░] 72%
MODE: STABILIZE  [ARM]
```

## Project Milestones Overview

|#|Milestone                              |Key Concepts                                 |
|-|---------------------------------------|---------------------------------------------|
|1|ESP-IDF setup + FreeRTOS LED blink task|Toolchain, tasks, priorities                 |
|2|GPIO — buttons, LEDs, buzzer           |GPIO driver, interrupts, debounce            |
|3|ADC — joystick input task              |ADC calibration, multisampling               |
|4|I2C bus setup + accelerometer driver   |I2C protocol, register maps, sensor fusion   |
|5|SSD1306 OLED driver + display task     |I2C mutex, framebuffer, text rendering       |
|6|FreeRTOS queues + inter-task comms     |Queues, semaphores, task notification        |
|7|PID control loop task                  |PID theory, tuning, real-time scheduling     |
|8|PWM motor output via ledc driver       |ledc driver, PWM frequency, duty cycle       |
|9|Full system integration + tuning       |Priority inversion, watchdogs, stress testing|

-----

## Decisions & Progress Notes

> Running log of hardware/design decisions and open action items, updated as the project progresses.

**Hardware decisions:**
- IMU: **MPU-6050-compatible** device (I2C), accepts MPU-6050 and MPU-6500 `WHO_AM_I` values

**Pin map (see `schematic/`):**

| Signal | GPIO | Notes |
|---|---|---|
| I2C SDA / SCL (MPU-6050 + SSD1306) | 23 / 22 | internal pull-ups; add 4.7k externals if the bus is flaky |
| Joystick VRx / VRy | 32 / 33 | ADC1 CH4/CH5, 12 dB atten |
| Joystick SW = mode button | 25 | active-low, interrupt |
| Arm button | 21 | active-low, interrupt |
| Arm LED / Mode LED | 14 / 12 | 220 ohm series; GPIO12 is a strapping pin, keep the LED to GND |
| Buzzer (active) | 15 | |
| L293D EN1 (PWM) / IN1 / IN2 | 26 / 27 / 13 | ledc 5 kHz, 10-bit; GPIO16/17 avoided (PSRAM) |

**Status as of 2026-11-17:**
- Milestones 1-7 — software complete (see earlier notes: mailboxes, task notification, angle-mode PID)
- Milestone 2 (mode select) — joystick press (GPIO25) toggles MANUAL/STABILIZE; mode LED lights in STABILIZE
- Milestone 8 (motor PWM) — `motor.c`: L293D channel 1, signed `motor_set(-100..100)` sets direction via IN1/IN2 and speed via ledc duty on EN1
- Milestone 9 (integration) — `pid_task` drives the motor: MANUAL = stick X, STABILIZE = roll PID output; motor is forced to 0 when disarmed or when the IMU is silent for 50 ms. OLED `STK` line shows `M` = motor command
- Builds clean on ESP-IDF v6.0.1 (no warnings); **not yet flashed/verified on hardware**

**Open action items:**
- Flash and verify: motor direction vs. stick, mode button, GPIO12 boot with LED fitted
- Tune PID gains on hardware (P first, then D, then I)
- Calibrate IMU level offsets and axis orientation
- Yaw is gyro-integrated and drifts; absolute heading needs a magnetometer
- Optional: add `pid_task` to the task watchdog so a hung task cannot leave the motor spinning

-----

## ESP-IDF Quick Reference

```bash
# Run once per terminal session — adds idf.py and compilers to PATH
source ~/.espressif/v6.0.1/esp-idf/export.sh

# Run once per project or when switching chips
idf.py set-target esp32

# Compile
idf.py build

# Flash to board
idf.py -p /dev/ttyUSB0 flash

# Serial monitor (exit: Ctrl+])
idf.py -p /dev/ttyUSB0 monitor

# Flash + monitor in one step (most common during development)
idf.py -p /dev/ttyUSB0 flash monitor
```

**Tips:**
- Find your port: `ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null`
- Stop monitor: **Ctrl+]**

-----

## Wokwi simulation

A Wokwi replica of this prototype lives in `sim/wokwi-flight-controller/`
(diagram.json + wokwi.toml + run screenshots): MPU-6050 and SSD1306 on the
shared I2C bus (GPIO23/22), joystick (32/33/25), ARM button (21) and MODE
via joystick switch, ARM/MODE LEDs (14/12), buzzer (15). The L293D + DC
motor are shown as PWM/FWD/REV indicator LEDs on GPIO26/27/13 because
Wokwi has no L293D/DC-motor part. Build with `idf.py build && idf.py uf2`,
then upload the UF2 at wokwi.com/projects/new/esp32 with this diagram —
buttonexpect IMU `WHO_AM_I 0x68` and SSD1306 `0x3C` detections at boot.
Note Wokwi's joystick is mirrored (sim-right reads −100% X). Details and
live-test evidence: `sim/wokwi-flight-controller/README.md`.
