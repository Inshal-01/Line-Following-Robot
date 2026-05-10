# Advanced Line-Following Robot with Obstacle Avoidance & Gradient Assist

This repository contains the Arduino code for an autonomous line-following robot. This robot features a Proportional-Derivative (PD) control system for smooth steering, obstacle avoidance logic to prevent it from getting struck to obstacles, and an integrated gyroscope to detect gradient and boost power and speed on ramps.

## Key Features

* Smooth Line Tracking: Uses a PD controller (Proportional, Derivative) utilizing 4 IR sensors to calculate line error and steer without aggressive oscillations. The Integral term is intentionally set to 0 to prevent windup on sharp curves.
* Obstacle Avoidance: Uses an HC-SR04 Ultrasonic sensor to detect obstacles under 8cm. It features an alternating escape strategy, remembering its last evasive turn (left or right) and alternating the next time to prevent getting trapped.
* Dynamic Hill Assist: Integrates an MPU6050 gyroscope/accelerometer to calculate the robot's pitch. If an incline greater than 6 degrees is detected, it automatically applies a speed boost to prevent stalling.
* PID Reset: Automatically wipes accumulated error memory after an obstacle dodge so the robot does not overcompensate when trying to re-acquire the line.

## Hardware Used:  

* 1x Arduino UNO R3 (Microcontroller)
* 1x Motor Driver Shield (v1)
* 2x DC Gear Motors
* 4x IR Sensors
* 1x HC-SR04 Ultrasonic Distance Sensor
* 1x MPU6050 Gyroscope/Accelerometer Module
* Chassis, wheels, and a suitable power supply

## Pin Configuration

| Component | Arduino Pin / Shield Port |
| :--- | :--- |
| Left Motor | Motor Port 1 (M1) |
| Right Motor | Motor Port 2 (M2) |
| IR Sensor 1 (Far Left) | A0 |
| IR Sensor 2 (Mid Left) | A1 |
| IR Sensor 3 (Mid Right) | A2 |
| IR Sensor 4 (Far Right) | A3 |
| Ultrasonic TRIG | D12 |
| Ultrasonic ECHO | D10 |
| MPU6050 SDA | A4 (or standard SDA pin) |
| MPU6050 SCL | A5 (or standard SCL pin) |

## Required Libraries

To compile this code, install the following libraries via the Arduino Library Manager:

1. Adafruit Motor Shield library
2. MPU6050 library
3. math.h and Wire.h

## How to Use and Tuning Guide

1. Assemble the hardware according to the pin configuration above.
2. Upload the .ino file to your Arduino.
3. Place the robot on a track with a distinct, high-contrast line.
4. Tuning the PD Controller: You may need to adjust the variables at the top of the code based on your motor speed and chassis weight:
   * Kp (Proportional - Default 25): Increase if the robot slow in resposing to turns. Decrease if it overshoots the line.
   * Kd (Derivative - Default 15): Increase to dampen wobbling. Decrease if the steering feels too stiff.
   * baseSpeed (Default 80): The standard cruising speed.

