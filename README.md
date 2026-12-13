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
to 0 when disarmed or when the IMU is silent for 50 ms. The OLED shows
pitch/roll/yaw, PID outputs, stick + motor command, and mode/arm/IMU
status. Yaw is gyro-integrated and drifts — no magnetometer yet.

Status: firmware complete and verified live in the Wokwi simulator
(13 Dec 2026, see below); not yet run on real hardware. Open: flash and
verify motor direction/mode button on the bench, tune PID gains, calibrate
IMU level offsets.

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
