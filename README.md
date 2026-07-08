# Rover Translation Firmware

ESP32 firmware (PlatformIO, Arduino framework) that drives the three DC motors on one side of a rover, closing the velocity loop locally and taking its setpoints over UART from a master CPU (a Raspberry Pi in the original setup). The same firmware image runs on both sides of the rover — left and right are not distinguished by configuration, only by the setpoints the master sends.

> **Status:** archived. Kept as-is for reference.

This firmware ran on the rover entered in NASA's Human Exploration Rover Challenge (HERC) 2025, where it placed 6th worldwide.

## How it works

Every control cycle (fixed at 20 ms):

1. The master sends three space-separated floats over serial — `forward middle backward` — one target angular speed per wheel.
2. Each wheel's quadrature encoder is read through the ESP32's hardware pulse counter (PCNT), and the raw speed is smoothed with a Kalman filter.
3. A discrete PI controller compares the filtered speed against the setpoint and produces a PWM duty cycle per motor.
4. Motors are driven through `ledc` PWM, with active braking when the setpoint is near zero.

## Hardware

- ESP32 dev board (`nodemcu-32s`), one per rover side
- 3x DC motors with quadrature encoders
- 3x motor driver channels (H-bridge, PWM forward/backward per motor)
- UART link to a master CPU (Raspberry Pi) sending speed setpoints

### Pin mapping

| Wheel      | Motor PWM (fwd / bwd) | Encoder (A / B) |
|------------|------------------------|-------------------|
| Forward    | GPIO 12 / 13            | GPIO 4 / 5         |
| Middle     | GPIO 14 / 15            | GPIO 21 / 22       |
| Backward   | GPIO 16 / 17            | GPIO 25 / 26       |

## Serial protocol

- Baud rate: `115200`
- One line per update: `<forward> <middle> <backward>\n`, each value a target speed in rad/s
- If no valid line arrives within a cycle, the last received setpoints keep being used

## Project structure

Standard PlatformIO layout:

```
src/main.cpp           → entry point
lib/SerialControl/       → UART protocol: parses setpoints, drives the control loop cadence
lib/DriverControl/       → per-wheel PI controller + Kalman filter on encoder speed
lib/DriverEncoder/        → quadrature encoder reading via ESP32 PCNT hardware counters
lib/DriverMotor/          → low-level PWM motor driver (ledc)
lib/PreCompile/           → shared includes
platformio.ini            → environment config (nodemcu-32s / arduino framework)
```

## Build and upload

With [PlatformIO](https://platformio.org/) installed:

```bash
pio run              # build
pio run -t upload    # upload to the ESP32 board
```

Environment defined in `platformio.ini`: `env:nodemcu-32s`.
