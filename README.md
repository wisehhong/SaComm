# SaComm

## Problem
Enhancing rear-perception and blind-spot mitigation in low-visibility environments.

## Abstract
SaComm is a wearable prototype that improves rear-proximity awareness for night commuters by using two LD2410C mmWave radar sensors mounted on a headband and an ESP32-C3 microcontroller. The system parses raw UART data with a finite-state-machine to detect approaching motion while filtering noise and static objects. Alerts are provided via an LED and buzzer. Prototype 2 (dual-sensor) reduced mean start error substantially versus Prototype 1, demonstrating improved angular coverage and responsiveness.

## Hardware
- 2 × LD2410C mmWave radar sensors
- 1 × ESP32-C3 microcontroller
- Buzzer, LED, headband mount, power bank

## Features
- Robust detection in darkness, rain, and fog due to mmWave radar
- FSM-based filtering to reduce false positives from micro-movements
- Dual-sensor design for wider angular coverage and improved accuracy

## Getting Started
1. Open the Arduino sketches in the `code/` folder (`single_sensor` and `double_sensor`).
2. Select the `ESP32-C3` board in the Arduino IDE and set the correct port.
3. Upload the appropriate `.ino` sketch to the board.

## Notes
- Tests showed Prototype 2 significantly reduced start-distance error at both 0° and 60° approach angles.
- Future work: haptic feedback, Bluetooth app integration, and further sensor fusion.

## Files of interest
- `code/double_sensor/double_sensor.ino` — dual-sensor firmware
- `code/single_sensor/single_sensor.ino` — single-sensor firmware
