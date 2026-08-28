# SmartNav: Multi-Sensor Navigation System for Assistive Mobility

## Overview

SmartNav is a deterministic, bare-metal embedded navigation system developed on the STM32 NUCLEO-F401RE for assistive mobility applications. The system integrates multiple proximity sensors, real-time hazard assessment, fuzzy-logic-based haptic feedback, and Bluetooth telemetry to provide directional awareness and emergency alerts.

## Hardware

- STM32 NUCLEO-F401RE
- 3 × HC-SR04 Ultrasonic Sensors
- IR Proximity Sensor
- HC-05 Bluetooth Module
- Haptic Feedback Actuator

## Software & Technologies

- Embedded C
- Bare-Metal Programming
- STM32
- Sensor Fusion
- Signal Conditioning
- Fuzzy Logic
- PWM
- UART
- SysTick Scheduling
- DWT Cycle Profiling

## Key Features

- Deterministic bare-metal execution without an RTOS
- Multi-sensor integration using three ultrasonic sensors and an IR proximity sensor
- Median-filtered sensor signal conditioning
- Weighted hazard-scoring algorithm for directional threat assessment
- Fuzzy-logic-driven PWM haptic feedback
- UART-based Bluetooth telemetry
- Real-time SOS alert propagation

## System Architecture

Sensor inputs → Signal Conditioning → Hazard Assessment → Fuzzy Logic Controller → PWM Haptic Feedback

                                                             ↓
                                                     Bluetooth Telemetry

## Hardware Implementation

The system was physically assembled and tested using the STM32 NUCLEO-F401RE and integrated sensors.

## Results

Hardware-level testing and sensor calibration were performed to validate deterministic real-time response under multi-sensor integration constraints.

## Media

### Hardware Implementation

<!-- Add hardware image here -->

### Bluetooth Application

<!-- Add application image here -->

### Demonstration Video

<!-- Add demonstration video link here -->

## Repository Structure

```text
SmartNav-Multi-Sensor-Navigation-STM32/
│
├── README.md
├── Firmware/
├── Hardware/
├── Documentation/
├── Images/
└── Video/

