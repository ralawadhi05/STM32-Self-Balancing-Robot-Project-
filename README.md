# STM32 Self-Balancing Robot

**Embedded Robotics · FreeRTOS · Sensor Fusion · Cascaded Feedback Control**

A two-wheel robotic platform developed for COE411 — Embedded and Cyber-Physical Systems at the American University of Sharjah, Fall 2026. The system combines real-time motion sensing, encoder feedback and motor actuation to investigate autonomous balancing.

![Assembled self-balancing robot](Images/robot.png)

[Watch the original hardware demonstration](Demo/demonstration.mp4)

## System architecture

![Original system block diagram](Images/system_diagram.png)

The implemented firmware uses an MPU6050 inertial sensor, STM32 NUCLEO-L476RG, TB6612FNG dual motor driver and two DC motors with quadrature encoders.

```mermaid
flowchart LR
    IMU[MPU6050] --> F[Complementary filter]
    ENC[Wheel encoders] --> S[Outer speed PI]
    S -->|Desired tilt| PID[Inner angle PID]
    F -->|Estimated tilt| PID
    PID --> D[TB6612FNG motor driver]
    D --> M[Two DC motors]
    M --> ENC
    M --> IMU
    PID --> Q[Telemetry mailbox]
    Q --> T[Serial monitor]
```

## Hardware and interfaces

| Component | Function |
|---|---|
| STM32 NUCLEO-L476RG | Real-time control and peripheral interfaces |
| MPU6050 | Three-axis acceleration and angular-rate sensing |
| TB6612FNG | Motor direction, PWM and standby control |
| Two geared DC motors with encoders | Wheel motion and quadrature feedback |
| Power supply and chassis | Electrical power and mechanical support |

![Original wiring diagram](Images/wiring_diagram.png)

### Firmware pin mapping

| Interface | Pins |
|---|---|
| MPU6050 I²C | PB9 SDA, PB8 SCL |
| Motor A | D5 PWM, D7 IN1, D8 IN2 |
| Motor B | D6 PWM, D4 IN1, D3 IN2 |
| Motor driver standby | D2 |
| Left encoder | D9, D10 |
| Right encoder | A0, A1 |

The firmware configures I²C at 400 kHz and accesses the MPU6050 at address 0x68. Check physical wiring, motor power requirements and common ground before operation.

## Sensor fusion and feedback control

At startup, 500 stationary IMU samples establish the balance reference and gyroscope offset. The complementary filter combines integrated angular velocity with the accelerometer-derived pitch:

```text
angle = 0.98 × (previous_angle + gyro_rate × dt)
        + 0.02 × accelerometer_angle
```

The outer wheel-speed PI controller calculates a desired tilt, limited to ±6 degrees. The inner angle PID controller converts tilt error into a signed motor command, with derivative action on measured angular rate. Encoder counts are obtained through interrupt-driven quadrature decoding and briefly protected while being read.

| Parameter | Firmware configuration |
|---|---:|
| Complementary filter alpha | 0.98 |
| Angle Kp / Ki / Kd | 18.0 / 0.0 / 0.4 |
| Speed Kp / Ki | 0.002 / 0.00005 |
| Maximum desired tilt | 6° |
| Fall cutoff | 35° |
| Maximum PWM command | 200 |

The gains are starting values in the submitted firmware, not certified or experimentally optimized gains.

## FreeRTOS architecture

| Task | Priority | Configured period | Stack |
|---|---:|---:|---:|
| balanceTask | Idle + 3 | 5 ms (200 Hz) | 512 words |
| telemetryTask | Idle + 1 | 200 ms (5 Hz) | 512 words |

```mermaid
sequenceDiagram
    participant B as Balance task (200 Hz)
    participant Q as One-slot queue
    participant T as Telemetry task (5 Hz)
    B->>B: Read sensors and calculate motor command
    B->>Q: xQueueOverwrite(latest telemetry)
    T->>Q: xQueuePeek()
    Q-->>T: Latest controller snapshot
    T->>T: Print serial telemetry
```

The higher-priority balancing task uses vTaskDelayUntil for periodic release. The single-element telemetry mailbox avoids waiting for a consumer to free queue space. The encoder interrupt routines do not invoke FreeRTOS APIs. Actual timing depends on hardware execution and scheduling; the configured periods are not independently measured deadline guarantees.

## Safety and startup behavior

- Motor driver starts in standby during IMU initialization and calibration.
- Failed sensor initialization or RTOS setup prevents normal operation.
- When the estimated tilt exceeds 35°, the firmware stops the motors, disables the motor driver, publishes a fall indication and suspends the control task.
- PWM saturation, deadband compensation and integral limits constrain controller output.

![Original program flowchart](Images/flowchart.png)

## Source code and reproduction

[Original firmware — final_balancing_freertos.ino](Code/final_balancing_freertos/final_balancing_freertos.ino)

Use the Arduino IDE with the STM32duino board package, selecting NUCLEO-L476RG. Install STM32duino FreeRTOS, Adafruit MPU6050 and Adafruit Unified Sensor, together with their required dependencies. The firmware uses Wire and Arduino core functions. Open the sketch, verify pin mappings, compile and upload. Serial telemetry is configured for 115200 baud.

Calibrate with the robot supported upright and stationary. Test motor polarity and encoder direction with wheels safely raised before testing balancing.

## Demonstration and project scope

The original hardware photograph, wiring diagram, architecture diagram, flowchart and demonstration video are included in this repository. The submitted code implements IMU-based tilt estimation, encoder-based speed feedback, cascaded control and RTOS telemetry. Ultrasonic obstacle detection and smartphone control are proposed extensions, not implemented features of the supplied sketch. No independent hardware or compilation tests were performed during this portfolio import.

## Team

Rouda Alawadhi, Mariam Al Nuaimi and Jory Alkhoori.

Collaborative COE411 coursework, American University of Sharjah, Fall 2026. Original team firmware and media retained; student ID fields omitted from portfolio documentation. Keep this repository private unless the team and course authorize redistribution. Original images and video have not been independently reviewed for visible personal identifiers.
