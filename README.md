# ESP32 Flight Controller

An ESP32 flight-controller firmware (ESP-IDF, FreeRTOS): MPU-6050 IMU and
SSD1306 OLED on a shared I2C bus, joystick input over ADC, arm/mode buttons,
LEDs and a buzzer, and a PID loop whose output drives a DC motor through an
L293D so the control output is visible on the bench (a brushed motor +
driver stand-in for a real ESC).

Tasks: `pid_task` (4), `imu_task` (3), `button_task` (2), `joystick_task`
(1), `display_task` (1, only if the OLED probes OK). Modes: MANUAL passes
stick X to the motor; STABILIZE commands roll/pitch angles from the stick
(±30° at full deflection) and shows the roll PID output. The motor is forced
to 0 when disarmed or when the IMU is silent for 50 ms. `pid_task` is on the
1 s task watchdog (panic → reboot, comes up disarmed), and `imu_task`
calibrates gyro bias from 1 s of still samples at boot. The OLED shows
pitch/roll/yaw, PID outputs, stick + motor command, and mode/arm/IMU
status. Yaw is gyro-integrated and drifts — no magnetometer yet.

Status: firmware complete; flashed on the bench 17 Nov 2026 (boots clean,
MPU-6500 detected, 100 Hz loop) and verified live in the Wokwi simulator
(13 Dec 2026, see below). Watchdog/gyro-bias/host-test work merged into
main 13 Dec 2026: PID gains Kp 4 / Ki 0.1 / Kd 1.25 sim-tuned (5.6%
overshoot, 1.2 s settle in `tests/`). Open: joystick is powered from 5 V on
the bench (centre reads ~2.53 V — move to 3V3), OLED not detected on the
bench at 0x3C/0x3D (check wiring on IO22/23), interactive bench check of
arm/mode buttons and motor direction, tune PID on a hinged rig (the bench
motor does not move the IMU), IMU level trim (roll reads −4.5° at rest),
magnetometer for absolute yaw.

## Wiring

Bench board is an ESP32-WROVER (PSRAM unused in `sdkconfig`); firmware
targets plain `esp32`.

| Signal | GPIO | Notes |
|---|---|---|
| IMU + OLED SDA / SCL | 23 / 22 | Shared bus behind a mutex; MPU-6050 at 0x68, SSD1306 at 0x3C |
| Joystick VRx / VRy / SW | 32 / 33 / 25 | ADC1 CH4/CH5; SW press toggles MANUAL/STABILIZE |
| Arm button | 21 | Active-low |
| Arm LED / Mode LED | 14 / 12 | 220 Ω series; GPIO12 is a strapping pin, LED to GND |
| Buzzer | 15 | Active buzzer |
| L293D EN1 / IN1 / IN2 | 26 / 27 / 13 | ledc PWM 5 kHz, 10-bit; GPIO16/17 avoided (PSRAM) |

Schematic renders are in `schematic/`.

## Build and flash

```bash
source ~/.espressif/v6.0.1/esp-idf/export.sh
idf.py set-target esp32 build
idf.py -p /dev/ttyUSB0 flash monitor
```

## Wokwi simulation

A pin-for-pin replica lives in
[`sim/wokwi-flight-controller/`](sim/wokwi-flight-controller/) — L293D +
motor shown as PWM/FWD/REV indicator LEDs, since Wokwi has no such parts.
Build with `idf.py build && idf.py uf2`, upload the UF2 at
[wokwi.com/projects/new/esp32](https://wokwi.com/projects/new/esp32) with
that folder's `diagram.json`, and expect serial detections
`WHO_AM_I 0x68` (IMU) and `0x3C` (SSD1306) at boot. Note Wokwi's joystick
is mirrored: sim-right reads −100% X. Details:
[`sim/wokwi-flight-controller/README.md`](sim/wokwi-flight-controller/README.md).
