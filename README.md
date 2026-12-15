# ESP32 Quadcopter Firmware

Firmware for a 4-motor DIY quadcopter controlled by an ESP32, powered by a 3.7V LiPo battery with a voltage boost converter and MOSFET + flyback diode motor drivers.

## Overview
- **Microcontroller:** ESP32
- **Power Stage:** 3.7V LiPo battery with DC-DC voltage booster
- **Motor Driver:** 4-channel MOSFET + flyback diode stage controlled via ESP32 PWM
- **Control Method:** [ex. Wi-Fi / Bluetooth / ESP-NOW / Serial]

## Hardware Components
- 1x ESP32 development board
- 4x Motors ([scrie aici tipul exact: brushed coreless sau brushless + modelul])
- 4x MOSFETs ([ex. IRLZ44N / SI2302 — sau lasa doar "4x MOSFETs" daca nu stii codul])
- 4x Flyback Diodes ([ex. 1N5819 — sau lasa doar "4x Diodes"])
- 1x DC-DC Voltage Booster
- 1x 3.7V LiPo Battery

## Pinout
| Motor | ESP32 GPIO |
| :--- | :---: |
| Motor 1 (Front-Left) | GPIO [X] |
| Motor 2 (Front-Right) | GPIO [X] |
| Motor 3 (Rear-Left) | GPIO [X] |
| Motor 4 (Rear-Right) | GPIO [X] |

## How to Use
1. Open `esp32_drone.ino` in **Arduino IDE** (with the ESP32 board package installed).
2. Install any required libraries: MPU650 by Electronic Cats, WiFi, WebServer.
3. Select your ESP32 board and COM port, then click **Upload**.

## Safety Note
Always test the motor outputs with the propellers removed first.
