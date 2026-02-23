# Drone Flight Controller

A PID-stabilized quadcopter flight controller built on **Arduino Pro Mini** (ATmega328P) with **MPU6050** IMU, **4x ESC** motor control, and **HC-05 Bluetooth** telemetry. Includes a full physics simulation to verify hovering stability before flight.

## Features

- **MultiWii-style PID** — P on angle error, D on gyro rate (kick-free derivative)
- **Complementary filter** (α=0.996) for sensor fusion (gyro + accelerometer)
- **X-frame motor mixing** for 4 brushless motors (CCW/CW alternating)
- **250 Hz control loop** with timing-drift compensation
- **Bluetooth JSON telemetry** at 10 Hz for real-time monitoring
- **Simulation mode** — test full PID loop without spinning motors
- **Two-step arming** safety sequence
- **Anti-windup** with I-term gating on large errors

## Hardware

| Component | Spec |
|-----------|------|
| MCU | Arduino Pro Mini 5V / 16 MHz (ATmega328P) |
| IMU | MPU6050 (GY-521 breakout) via I2C 400 kHz |
| ESC | 4x 10-20 A BLHeli (Servo PWM 1000-2000 µs) |
| Motors | 4x brushless 1806-2204 class |
| Bluetooth | HC-05 module (SoftwareSerial 9600 baud) |
| Battery | 3S LiPo 11.1 V, 1300-1500 mAh |
| Frame | 250 mm X-configuration |

See [`docs/circuit_diagram.txt`](docs/circuit_diagram.txt) for full wiring details.

## Project Structure

```
drone_fc/                 Arduino sketch
├── drone_fc.ino          Main flight controller
└── src/
    ├── config.h          Pin assignments, PID gains, constants
    ├── imu.h / imu.cpp   MPU6050 driver + complementary filter
    ├── pid.h / pid.cpp   PID controller with anti-windup
    ├── motors.h / motors.cpp        ESC Servo PWM output
    └── bluetooth_debug.h / .cpp     HC-05 telemetry module
sim/
└── drone_sim.py          Physics simulation (rigid body + PID)
scripts/
└── build.sh              Compile / upload / serial monitor
docs/
├── circuit_diagram.txt   Text-based wiring diagram & BOM
└── sim_results/          Generated simulation plots (gitignored)
```

## Quick Start

### Prerequisites

```bash
brew install arduino-cli          # macOS
arduino-cli core install arduino:avr
arduino-cli lib install Servo
```

### Build & Upload

```bash
# Compile only
./scripts/build.sh

# Compile + upload (connect FTDI adapter first)
./scripts/build.sh upload

# Serial monitor (115200 baud)
./scripts/build.sh monitor
```

### Run Simulation

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python3 sim/drone_sim.py
```

Plots are saved to `docs/sim_results/`.

## Serial Commands

| Key | Action |
|-----|--------|
| `a` | Arm (send twice within 1 s to confirm) |
| `d` | Disarm (immediate) |
| `+` / `-` | Throttle ±10 µs |
| `s` | Print full status |
| `p` | Print PID gains |
| `m` | Toggle simulation mode (disarmed only) |

## Simulation Results

Tested with a rigid-body physics model (mass 0.5 kg, 250 mm frame, I = 0.005 kg·m²):

| Scenario | Roll RMS | Pitch RMS | Settling | Rating |
|----------|----------|-----------|----------|--------|
| Static hover | 0.06° | 0.03° | instant | Excellent |
| 15° tilt recovery | 1.97° | 2.58° | ~3 s | Good |
| Step disturbance (0.03 N·m) | 0.21° | 0.09° | instant | Excellent |
| Continuous random wind (10 s) | 3.57° | 3.47° | — | Marginal |

> Yaw drifts without a magnetometer — this is expected and by design.

## PID Tuning

Default gains in `src/config.h`:

| Axis | Kp | Ki | Kd |
|------|----|----|-----|
| Roll | 5.0 | 3.0 | 12.0 |
| Pitch | 5.0 | 3.0 | 12.0 |
| Yaw | 4.0 | 2.0 | 0.0 |

Adjust these for your frame. Keep the D/P ratio around 2-3 for stable damping.

## Safety

> **WARNING:** This is experimental software for educational purposes. It has **not** been certified for manned or commercial flight. Always use propeller guards during testing. Never arm outside of simulation mode without verifying all hardware connections.

- Motors are **not driven** while simulation mode is active (default: ON)
- Arming requires a **two-step confirmation** (`a` → `a` within 1 second)
- Mode switching is **blocked while armed**
- PID output and motor PWM are hard-clamped to safe ranges
- ESC signals are constrained to 1000-2000 µs at all times

## License

MIT
