# ROS 2 Mobile Robot Drive System

This repository presents the design and implementation of a cost-efficient differential drive system for a mobile robot. The project integrates hardware modifications, embedded control, ROS 2 communication, and system identification using MATLAB/Simulink.

---

## Overview

The system was developed to achieve reliable closed-loop velocity control of a differential drive robot using low-cost components. The project combines:

- Embedded PI motor control on Teensy 4.1
- Encoder-based feedback for wheel velocity estimation
- ROS 2 + micro-ROS for command and telemetry exchange
- MATLAB/Simulink-based system identification and validation
- Custom mechanical design for encoder integration

---

## System Architecture

Keyboard Teleop (ROS 2 Node)
↓
/cmd_vel
↓
micro-ROS (Teensy 4.1)
↓
PI Controller
↓
Motor Driver (MDD10A)
↓
DC Motors (Left/Right)
↓
Encoders
↓
Feedback (RPM / Odometry)

---

## Hardware Implementation

### Mechanical Modifications

- The original chassis was reused and mechanically adapted for the new drive system
- Custom encoder mounting solution was designed to replace low-resolution stock encoders

### Encoder Integration

- Original low-resolution magnetic encoders were **desoldered and removed**
- High-resolution encoders were mounted using:
  - **Custom-designed brackets (Creo CAD)**
  - **3D printing (FDM)**
- A **belt and pulley mechanism** was introduced to:
  - enable proper encoder coupling
  - maintain alignment and stability
  - avoid direct shaft mounting limitations

This ensured improved measurement accuracy and reliable feedback for closed-loop control.

---

## Control System

- PI controller implemented on Teensy 4.1
- PWM-based motor actuation via MDD10A driver
- Encoder feedback used for real-time speed regulation

### Key Design Decisions

- **PI instead of PID**
  - Encoder feedback is discrete and noisy
  - Derivative term leads to instability and noise amplification

- **Integrator clamping**
  - Prevents windup due to actuator saturation

---

## System Identification

- MATLAB System Identification Toolbox used
- First-order and second-order models evaluated
- First-order model selected for simplicity and robustness
- Transfer Function = 0.1893/(1 - 0.5381 z⁻¹)
- Sample time: 0.1 s

---

## Results

- Successful closed-loop speed tracking under:
  - no-load conditions
  - loaded conditions (~35 kg) on flat and 10° inclined surfaces
- Observed reduction in system gain under load
- Experimental validation aligned closely with simulated model
