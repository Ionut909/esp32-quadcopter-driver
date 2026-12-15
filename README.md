# ESP32 Quadcopter Firmware

Firmware for a 4-motor DIY quadcopter controlled by an ESP32, powered by a 3.7V LiPo battery with a voltage boost converter and MOSFET + flyback diode motor drivers.

![ESP32 Quadcopter](drona.jpeg)

## Overview
- **Microcontroller:** ESP32
- **Power Stage:** 3.7V LiPo battery with DC-DC voltage booster
- **Motor Driver:** 4-channel MOSFET + flyback diode stage controlled via ESP32 PWM
- **Control Method:** [ex. Wi-Fi / Bluetooth / ESP-NOW / Serial]

## Hardware Components
- 1x ESP32 development board
- 4x Motors (brushed coreless 8520)
- 4x MOSFETs (SI2302)
- 4x Flyback Diodes (1N4148)
- 1x MT3608 boost
- 1x 3.7V LiPo Battery
- 470uF capacitor

## Pinout
| Motor | ESP32 GPIO |
| :--- | :---: |
| Motor 1 (Front-Left) | GPIO 27 |
| Motor 2 (Front-Right) | GPIO 14 |
| Motor 3 (Rear-Left) | GPIO 12 |
| Motor 4 (Rear-Right) | GPIO 13 |

## How to Use
1. Open `esp32_drone.ino` in **Arduino IDE** (with the ESP32 board package installed).
2. Install any required libraries: MPU650 by Electronic Cats, WiFi, WebServer.
3. Select your ESP32 board and COM port, then click **Upload**.

## Safety Note
Always test the motor outputs with the propellers removed first.
The STOP button immediately stops all motors.
If the phone disconnects, motors automatically stop after 600ms (WATCHDOG).

## PID Tuning
STEP 1 — Without propellers, check the Serial Monitor:
- Tilt the drone -> do P/R/Y values change logically?
- Arm + low throttle -> do the motors spin up smoothly?

STEP 2 — Tuning Kp (increase until it oscillates, then drop back to 60%):
- Kp_pitch / Kp_roll: start at 1.0, increase by 0.3

STEP 3 — Tuning Kd (eliminates fast vibrations):
- Kd_pitch / Kd_roll: start at 0.5, increase by 0.2

STEP 4 — Low Ki (corrects steady-state drift):
- Ki_*: keep at 0.01-0.05, increase only if it drifts

GOOD STARTING VALUES for 8520 motors:
- Kp=1.8  Ki=0.05  Kd=0.9

> **Note:** Inline comments explaining the PID implementation in the source code are written in Romanian.
