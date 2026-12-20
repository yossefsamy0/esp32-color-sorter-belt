# ESP32 Color Sorter Belt

A two-board color-sorting prototype built with an ESP32-CAM and a regular ESP32.

## How it works
- The regular ESP32 creates a Wi-Fi access point and runs a TCP server on port 5000.
- It drives the conveyor belt through an L298N motor driver and moves a servo to sort items.
- The ESP32-CAM joins that network, detects red / green / blue directly on-board (HSV-style thresholds, no OpenCV, no laptop), and replies with a single letter: `R`, `G`, `B`, or `U` for unknown.
- Servo positions: idle 0 degrees, red 30, green 45, blue 65.
- The belt runs continuously at low speed with continuous color detection (an earlier ultrasonic-sensor design was removed).

## Hardware
- ESP32-CAM (AI Thinker)
- ESP32 development board
- L298N motor driver + DC gear motor + conveyor belt
- Servo motor
- External 5V supply for the servo/motor (common ground with the ESP32)

## Setup
1. In both sketches, replace `CHANGE_ME` with the same Wi-Fi password (at least 8 characters).
2. Upload `controller/belt_controller.ino` to the regular ESP32 (needs the ESP32Servo library).
3. Upload `camera/color_sorter_camera.ino` to the ESP32-CAM (AI Thinker board, PSRAM enabled).
4. Power both boards and watch the Serial Monitor at 115200 baud.

## Status
Working prototype from a college robotics project. Color thresholds may need calibration for your lighting; use `CALIB_MODE` in the camera sketch to print detected colors. Repeated-cycle stability is still being tested.

## 3D Simulation
An interactive 3D simulation of this prototype is in [`simulation/index.html`](simulation/index.html). Download the repository and open that file in any browser — no internet or installation needed. Drag to rotate the 3D view. It simulates the project logic only and is not connected to real hardware.
