# SmartNav: Multi-Sensor Navigation System for Visually Impaired Users

## Overview

SmartNav is a real-time embedded navigation and assistive feedback system developed on the **STM32 NUCLEO-F401RE**. The system combines ultrasonic distance sensing, infrared sensing, haptic feedback, audio alerts, Bluetooth communication, and emergency SOS inputs to provide real-time environmental awareness.

The firmware is implemented using **bare-metal C with STM32 HAL**, with dedicated hardware interfaces for sensing, feedback, audio output, and wireless communication.

## System Features

* Three-direction ultrasonic obstacle detection using HC-SR04 sensors
* Infrared sensor-based pothole detection
* Median filtering for ultrasonic measurement noise reduction
* Weighted hazard scoring using front, left, and down sensor measurements
* Fuzzy-logic-based vibration intensity control
* Audio warnings using DFPlayer Mini and speaker
* Bluetooth-based status and emergency message transmission
* Dual SOS inputs
* Finite State Machine (FSM) for system-level alert management
* Real-time serial monitoring through PuTTY
* Hardware-level sensor acquisition and actuator control

---

## Hardware

| Component            | Purpose                                             |
| -------------------- | --------------------------------------------------- |
| STM32 NUCLEO-F401RE  | Main microcontroller                                |
| 3 × HC-SR04          | Front, left, and downward obstacle/distance sensing |
| MH-Sensor IR         | Infrared sensing and pothole detection              |
| Coin vibration motor | Haptic feedback                                     |
| 2N2222A              | Motor driver transistor                             |
| DFPlayer Mini        | Audio playback                                      |
| Speaker              | Audible alerts                                      |
| HC-05                | Bluetooth communication                             |
| KY-004 button        | External SOS input                                  |
| Onboard Blue Button  | Additional SOS input                                |

---

## Pin Mapping

| STM32 Pin | Peripheral  | Function               |
| --------- | ----------- | ---------------------- |
| PA0 (A0)  | ADC1_IN0    | IR sensor              |
| PA2       | USART2_TX   | PuTTY serial output    |
| PA3       | USART2_RX   | PuTTY serial interface |
| PA5 (D13) | TIM2_CH1    | Motor PWM              |
| PA6 (D12) | GPIO Input  | Down sensor ECHO       |
| PA7 (D11) | GPIO Input  | Front sensor ECHO      |
| PA8 (D7)  | GPIO Input  | Left sensor ECHO       |
| PA9 (D8)  | USART1_TX   | DFPlayer communication |
| PA10 (D2) | GPIO Output | Front sensor TRIG      |
| PB4 (D5)  | GPIO Output | Down sensor TRIG       |
| PB5 (D4)  | GPIO Output | Left sensor TRIG       |
| PB12      | GPIO Input  | External SOS button    |
| PC13      | GPIO Input  | Onboard SOS button     |
| PC6       | USART6_TX   | HC-05 RX               |
| PC7       | USART6_RX   | HC-05 TX               |

---

# System Architecture

```text
              ┌─────────────────────┐
              │   HC-SR04 Sensors   │
              │ Front / Left / Down │
              └──────────┬──────────┘
                         │
                         ▼
                ┌─────────────────┐
                │  Median Filter  │
                │    5 Samples    │
                └────────┬────────┘
                         │
                         ▼
                ┌─────────────────┐
                │ Hazard Analysis  │
                │ Weighted Score   │
                │ + Closest Object │
                └────────┬────────┘
                         │
          ┌──────────────┼──────────────┐
          │              │              │
          ▼              ▼              ▼
     IR Sensor      Fuzzy Logic       FSM
     Pothole        Motor Control     SAFE
     Detection           │            WARNING
          │              ▼            CRITICAL
          │        Vibration Motor    SOS
          │
          ├───────────────┐
          │               │
          ▼               ▼
      DFPlayer          HC-05
       + Speaker       Bluetooth
          │               │
          ▼               ▼
     Audio Alerts     Phone/Terminal
```

---

# Ultrasonic Distance Sensing

Three HC-SR04 ultrasonic sensors are used for directional environmental sensing:

* **Front**
* **Left**
* **Down**

For each measurement, the firmware generates a **10 µs TRIG pulse** and measures the duration of the corresponding ECHO pulse.

The measured echo duration is converted into distance in centimetres using the implemented firmware calculation.

A timeout mechanism is included so that invalid or missing echo responses are treated as the maximum configured sensing distance of **400 cm**.

---

# Algorithm 1 — Median Filter

Ultrasonic sensors can produce noisy or inconsistent individual measurements. SmartNav therefore collects **five distance samples** for each sensor.

The five values are sorted, and the middle value is selected:

```text
Sample 1
Sample 2
Sample 3  → Median
Sample 4
Sample 5
```

The median value is used as the filtered distance measurement.

This reduces the influence of individual abnormal measurements before the subsequent hazard-processing stage.

---

# Algorithm 2 — Weighted Hazard Score

The firmware calculates a weighted hazard score from the three filtered ultrasonic distances.

The weighting implemented in the firmware is:

```text
Front  = 60%
Left   = 30%
Down   = 10%
```

The implemented score is calculated from the inverse-distance terms:

```text
sf = 400 - Front Distance
sl = 400 - Left Distance
sd = 400 - Down Distance

Hazard Score = 6(sf) + 3(sl) + 1(sd)
```

where the sensor contribution is limited to non-negative values.

The front sensor therefore has the highest contribution to the calculated hazard score.

**Note:** The calculated hazard score is used as a hazard metric for monitoring. The current FSM state transition itself uses the closest measured ultrasonic distance, pothole detection, and SOS input.

---

# Algorithm 3 — Fuzzy-Logic Motor Control

The coin vibration motor provides haptic feedback to indicate the severity of the detected condition.

The motor is controlled using **TIM2 Channel 1 PWM** on PA5.

The firmware maps the closest ultrasonic distance to a vibration intensity.

The implemented control behaviour is:

| Closest Distance | Motor Behaviour      |
| ---------------- | -------------------- |
| ≥ 100 cm         | 0%                   |
| 20–99 cm         | Increasing vibration |
| 3–19 cm          | Strong vibration     |
| ≤ 2 cm           | 100%                 |

The control function provides a progressively increasing vibration intensity rather than using only a binary ON/OFF response.

The motor is driven through a **2N2222A transistor driver stage**.

---

# Infrared Pothole Detection

The IR sensor is connected to:

```text
PA0 → ADC1_IN0
```

The STM32 ADC operates at **12-bit resolution**.

The firmware reads the ADC value and compares it with the configured pothole threshold:

```text
IR_POTHOLE = 300
```

The current implementation considers:

```text
IR ADC value < 300
```

as a pothole detection condition.

---

# Algorithm 4 — Finite State Machine

SmartNav uses a four-state finite state machine to manage system behaviour:

```text
SAFE
  │
  ▼
WARNING
  │
  ▼
CRITICAL
  │
  ▼
SOS
```

The states are determined using SOS input, closest ultrasonic distance, and IR pothole detection.

### SAFE

Condition:

```text
Closest distance ≥ 100 cm
and no pothole
and no SOS
```

Actions:

* Motor OFF
* Safe status transmitted through UART
* Safe status transmitted through Bluetooth when the state changes

### WARNING

Condition:

```text
20 cm ≤ closest distance < 100 cm
```

Actions:

* Variable-intensity vibration
* Warning message through UART
* Warning message through Bluetooth
* Warning audio through DFPlayer

### CRITICAL

Condition:

```text
Closest distance < 20 cm
```

or:

```text
Pothole detected
```

Actions:

* 100% motor vibration
* Critical warning through UART
* Critical warning through Bluetooth
* Appropriate audio alert

The firmware distinguishes between a very close obstacle and a pothole when generating the critical alert.

### SOS

The SOS state is triggered by either:

* External SOS button on PB12
* Onboard button on PC13

Actions:

* Motor set to 100%
* Emergency message transmitted through UART
* Emergency message transmitted through Bluetooth
* SOS audio played through DFPlayer
* System returns to SAFE after the emergency alert sequence

---

# Audio Output — DFPlayer Mini

The DFPlayer Mini is connected through **USART1** at **9600 baud**.

Audio files are organized on the SD card using folders:

```text
01/001.mp3 → Warning: obstacle detected
02/001.mp3 → Critical: obstacle very close
03/001.mp3 → Pothole detected
04/001.mp3 → SOS emergency alert
```

The firmware sends an **8-byte serial command frame** to the DFPlayer Mini:

```text
7E FF 06 CMD 00 P1 P2 EF
```

Folder-based playback is used to select the appropriate alert.

---

# Bluetooth Communication

An **HC-05 Bluetooth module** provides wireless communication through USART6.

Configuration:

```text
USART6
TX → PC6
RX → PC7
Baud Rate → 9600
```

The HC-05 is used to transmit system status and emergency information.

Example messages include:

```text
SmartNav Ready - Bluetooth Connected!
SAFE: Path is clear
WARNING: Obstacle nearby!
CRITICAL: Stop! Obstacle very close!
CRITICAL: Pothole detected!
SOS: EMERGENCY ALERT! User needs help!
```

A voltage-divider interface is used between the STM32 transmit signal and the HC-05 RX input.

---

# SOS Input and Debouncing

SmartNav provides two SOS inputs:

```text
PB12 → External SOS button
PC13 → Onboard SOS button
```

The firmware implements a software timing-based debounce mechanism.

An SOS event is accepted only when the corresponding input has remained outside the previous trigger interval for at least **2 seconds**, reducing repeated triggering from a single button press.

---

# Serial Monitoring

USART2 is configured at:

```text
115200 baud
```

for monitoring system operation through a serial terminal such as PuTTY.

The firmware continuously reports:

```text
State
Front distance
Left distance
Down distance
IR ADC value
Hazard score
Motor percentage
```

Example output format:

```text
[WARNING ] F: 65cm L:120cm D:150cm IR: 420 Sc:...
```

This provides real-time visibility into the internal sensing and decision-making process.

---

# Hardware Implementation

The SmartNav system was physically assembled and tested using the STM32 NUCLEO-F401RE and the integrated sensing, feedback, audio, and Bluetooth subsystems.

![SmartNav Hardware](Images/SmartNav_Hardware.jpg)

---

# Bluetooth Terminal Output

The Bluetooth communication interface was tested by transmitting SmartNav status and alert messages wirelessly.

![Bluetooth Terminal Output](Images/Bluetooth_Terminal.jpg)

---

# Demonstration Video

A demonstration of the physically implemented SmartNav system is provided below.

[Watch the SmartNav Demonstration](Video/SmartNav_Demonstration.mp4)

---

# Firmware Structure

The firmware contains dedicated functions for:

```text
DWT_Init()
delay_us()
uart_print()
bt_send()

df_init()
df_send()
df_play()

read_ir()

set_motor()

get_dist()
median_dist()

hazard_score()
fuzzy_motor()
```

The main execution loop performs:

```text
1. Acquire ultrasonic measurements
2. Apply 5-sample median filtering
3. Read IR sensor
4. Calculate weighted hazard score
5. Determine closest obstacle
6. Calculate motor intensity
7. Detect pothole condition
8. Check SOS inputs
9. Determine FSM state
10. Execute audio, motor, UART, and Bluetooth actions
11. Transmit real-time diagnostic data
```

---

# Technologies

* **STM32 NUCLEO-F401RE**
* **Embedded C**
* **STM32 HAL**
* **GPIO**
* **ADC**
* **PWM**
* **UART**
* **HC-SR04**
* **DFPlayer Mini**
* **HC-05 Bluetooth**
* **Sensor Fusion**
* **Median Filtering**
* **Weighted Hazard Scoring**
* **Fuzzy-Logic Control**
* **Finite State Machine**

---

# Repository Structure

```text
SmartNav-Multi-Sensor-Navigation-STM32/
│
├── README.md
│
├── Firmware/
│   └── [STM32 firmware source files]
│
├── Images/
│   ├── SmartNav_Hardware.jpg
│   └── Bluetooth_Terminal.jpg
│
└── Video/
    └── SmartNav_Demonstration.mp4
```

---

# Project Outcome

SmartNav demonstrates the integration of multiple embedded sensing and communication peripherals into a real-time assistive navigation platform. The project combines physical hardware implementation with low-level firmware, signal processing, decision logic, actuator control, audio feedback, and wireless communication.

## Author

**Samyuktha S**

Electrical and Electronics Engineering
Amrita Vishwa Vidyapeetham, Coimbatore

[GitHub](https://github.com/ssamyuu) · [LinkedIn](https://www.linkedin.com/in/samyuktha18sureshkumar)
