# Autonomous Soccer-Playing Rover

🥇 **1st Place — 2026 Red Raider Soccer Competition** (Texas Tech University, ECE 3331 Robotics Lab)

A fully autonomous rover that navigates a game field, detects and identifies ping-pong balls by color, captures them, and delivers them to the correct goal — with zero external control or communication. Built from scratch for a head-to-head robotics competition under a strict parts list: all logic on a single Raspberry Pi Pico 2, power from one 9.6 V battery, and a hand-built (no pre-made driver module) motor circuit.

<!-- Add a photo or short GIF of the rover in action once available, e.g.: -->
<!-- ![Rover in action](docs/media/demo.gif) -->

## Overview

The rover runs a closed-loop behavioral cycle built around seven states — Search, Reposition, Approach, Capture, Sideline Correction, Score, and Avoid — driven by sensor fusion across time-of-flight, optical, color, and inertial sensors. Position is tracked continuously with wheel-encoder odometry and IMU heading, corrected opportunistically whenever a boundary line is crossed.

Key engineering constraints:
- Single Raspberry Pi Pico 2 (RP2350, dual-core Cortex-M33) for all onboard logic
- 9.6 V battery power, stepped down through two buck converters (5 V / 3.3 V rails)
- Custom motor driver circuit (TB6612FNG) — no off-the-shelf driver module
- Under 10 lb, fits within a 16-inch cube

## Hardware

| Subsystem | Component | Interface |
|---|---|---|
| Obstacle / ball detection | 3× VL53L3CX time-of-flight sensors | I2C (via mux) |
| Boundary / line detection | 2× TCRT5000 optical reflex sensors | ADC |
| Ball color classification | TCS34725 (SEN0212 breakout) | I2C (via mux) |
| Orientation / heading | Adafruit BNO055 IMU | I2C (via mux) |
| I2C address conflicts | TCA9548A 8-channel multiplexer | I2C |
| Motor current protection | 2× INA219 current sensors | I2C (via mux) |
| Distance traveled | 2× Hall-effect wheel encoders | GPIO interrupt |
| Drive | 2× DC motors via TB6612FNG H-bridge (custom PCB) | PWM + GPIO |
| Ball capture | 2× MG995 servos, 3D-printed capture tube | PWM |

Full schematics and PCB layouts are in [`hardware/`](hardware); the complete write-up (system design, PCB details, and derivations) is in [`docs/final-report.pdf`](docs/final-report.pdf).

## Software Architecture

Firmware is written in C++17 against the Raspberry Pi Pico C/C++ SDK, built with CMake.

```
src/
├── main.cpp            # Gameplay state machine and top-level control loop
├── shared_state.*       # Cross-module state shared by drivers/control
├── sensors/             # Per-sensor drivers (ToF, line, color, current, encoders, mux)
├── imu/                 # BNO055 driver (orientation + onboard calibration persistence)
└── control/             # Drive, PID heading control, servo, and positioning/odometry
config/
└── tuning.h             # All pin assignments, I2C addresses, PID gains, thresholds
third_party/
└── vl53l3cx/            # Vendored ST VL53LX API + custom Pico I2C platform layer
```

All hardware-dependent constants (pins, I2C addresses, PID gains, speeds, thresholds) live in `config/tuning.h`, so gameplay and driver logic never need to change to retune the rover.

### Gameplay state machine

1. **Search** — 180° rotational sweep, scanning with the center ToF sensor for a ball candidate, cross-checked against the side sensors to reject false positives (e.g. walls).
2. **Reposition** — if nothing is found, drive toward field-center with a randomized bias and restart the search.
3. **Approach** — close in on the detected object using live ToF distance as the stop condition, with an encoder-based fallback.
4. **Capture** — lower the ball mechanism, classify the ball's color, and route it toward the rover's own goal or the opponent's.
5. **Sideline Correction** — touch the nearest side wall to correct accumulated drift in both position and heading before making the goal run.
6. **Score** — drive to the target goal under heading PID and release the ball.
7. **Avoid** — interrupts any state when an obstacle is detected too close, pausing and rerouting before resuming.

## Building & Flashing

Requires the [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) and its toolchain.

```bash
export PICO_SDK_PATH=/path/to/pico-sdk
mkdir build && cd build
cmake ..
make -j4
```

Flash the resulting `soccer_rover_final.uf2` to a Pico 2 in BOOTSEL mode.

## Team

Built by Paul Adeboje, Brandon Runhaar, and [Jack Bell](https://github.com/jacksonrbell) for ECE 3331 (Robotics Lab) at Texas Tech University, Spring 2026.

## License

Released under the [MIT License](LICENSE).

