# Arduino Robot Car — EEEE1027 Report 1

**Student:** ZHANG, ZHIHAN (20889847)
**Module:** EEEE1027 · **Academic year:** 2026/2027 · **Group:** E10

## Overview

This repository holds the Arduino source code for a four-wheel robot car built for the EEEE1027 practical course. The car can follow a black line, stop after a set distance, climb a ramp and measure its angle, turn around on the spot, avoid an obstacle with an ultrasonic sensor, and be driven by a mobile phone over Bluetooth.

## Hardware

| Part | Detail |
|------|--------|
| Controller | Arduino Uno |
| Motor driver | L298N |
| Motors | 4 DC geared motors, 6.5 cm wheels |
| Display | 1602 LCD keypad shield |
| Line sensors | 2 IR sensors |
| Obstacle sensor | HC-SR04 ultrasonic |
| Inertia sensor | MPU-6050 IMU |
| Wireless link | HC-05 Bluetooth module |
| Distance measurement | 2 wheel encoders |

## Sketches

| Sketch | Task | What it does | Main sensors |
|--------|------|--------------|--------------|
| `TaskII_Straight/TaskII_Straight.ino` | Task II — Ramp | Drives forward, detects and climbs the ramp, shows the ramp angle on the LCD, stops at the top for 4 s, turns 360° on the spot, then goes down the ramp and stops. | MPU-6050 |
| `TrackChallenge1_BT/TrackChallenge1_BT.ino` | Challenge 1 — Line following | Follows the black line with two IR sensors, corrects the steering, sweeps to search for the line when it is lost, stops after 100 cm for 3 s, and stops at the finish line. Encoders measure the travelled distance. It also supports manual Bluetooth control with F/B/L/R/S. | 2 IR sensors, 2 encoders, HC-05 |
| `TaskIII_Obstacle_Avoid/TaskIII_Obstacle_Avoid.ino` | Task III — Obstacle avoidance | Moves forward at normal speed, slows down when the obstacle is 60 cm away, stops below 25 cm, reverses briefly, then turns until the path is clear and continues. (`AVOID = true`) | HC-SR04 |
| `TaskIII_Obstacle_Stop/TaskIII_Obstacle_Stop.ino` | Task III — Stop-only variant | Same as above, but it only stops and waits: once the obstacle is removed, the car goes forward again. It does not turn around the obstacle. (`AVOID = false`) | HC-SR04 |

> Note: the original `TaskIII_Obstacle_1` and `TaskIII_Obstacle_3` files were identical copies. Only the `AVOID = true` version is kept here as `TaskIII_Obstacle_Avoid`.

## Pin map (per sketch)

Motor driver: IN1 = A1, IN2 = A2, IN3 = A3, IN4 = D1 (Task II / III) or A4 (Track), ENA = D3, ENB = D11.

- IR line sensors: left = A5, right = D13 (Track).
- Wheel encoders: left = D12, right = D2 (Track).
- HC-SR04: Trig = D13, Echo = D12 (Task III).
- MPU-6050: SDA = A4, SCL = A5, address 0x68 (Task II).
- LCD: RS = 8, EN = 9, D4 = 4, D5 = 5, D6 = 6, D7 = 7.
- HC-05: hardware serial (D0 / D1), 9600 baud.

## Libraries

- `LiquidCrystal.h` — included with the Arduino IDE.
- `Wire.h` — included with the Arduino IDE.

No third-party library needs to be installed.

## How to upload

1. Open the Arduino IDE and install the Arduino Uno board package if needed.
2. Open the `.ino` file inside the sketch folder.
3. Select board **Arduino Uno** and the correct serial port.
4. Switch the battery pack off before uploading, and keep the car wheels free to move.
5. Click **Verify**, then **Upload**.
6. After the upload finishes, connect the battery pack again.

## Notes

- The left/right PWM offsets (`BASE_L`, `BASE_R`) and the speed percentages are tuned by hand for this chassis.
- The line-sensor polarity is calibrated automatically when the car starts on a white surface.

## License

Coursework submission for EEEE1027.
