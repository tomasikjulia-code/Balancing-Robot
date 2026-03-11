# Self-Balancing Robot - Raspberry Pi Pico W

A two-wheeled autonomous balancing robot built using the **Raspberry Pi Pico W**. This project implements real-time PID control and a web-based interface for remote operation.

---

## Overview

The goal of this project was to create a robot capable of maintaining its upright position using active stabilization. By processing data from an IMU sensor and adjusting motor speeds via a PID regulator, the robot compensates for tilt in real-time.

### Key Features:
* **Active Balancing:** PID-based control loop for stability.
* **Sensor Fusion:** Implementation of a **Complementary Filter** to combine Accelerometer and Gyroscope data.
* **IoT Control:** Web-based dashboard to configure Wi-Fi and control movement (Forward/Stop).
* **Obstacle Awareness:** Ultrasonic "eyes" for distance sensing.

---

## Hardware Components

| Component | Description |
| :--- | :--- |
| **Microcontroller** | Raspberry Pi Pico W (MicroPython) |
| **IMU Sensor** | MPU6050 (3-Axis Gyroscope & Accelerometer) |
| **Distance Sensor** | HC-SR04 Ultrasonic Sensor |
| **Motor Driver** | H-Bridge (L298N or similar) |
| **Motors** | DC Motors (Brushed) |
| **Power Supply** | 7.4V LiPo Battery |

---

## Control System

### PID Regulation
The stability is maintained by a **PID (Proportional-Integral-Derivative)** controller. The robot continuously calculates the error ($e$) between the current tilt angle and the vertical setpoint.

$$Output = K_p \cdot e(t) + K_i \int e(t) \, dt + K_d \frac{de(t)}{dt}$$

### Complementary Filter
To ensure a stable and fast angle reading, I implemented a **Complementary Filter**. This balances the long-term stability of the accelerometer with the short-term accuracy of the gyroscope:

`Angle = 0.98 * (Angle + Gyro_Data) + 0.02 * (Accel_Data)`

---

## Web Interface

The robot hosts a local web server (using MicroPython's `network` and `socket` libraries). 

1.  **Wi-Fi Config:** Users can enter their SSID and Password via the browser.
2.  **Movement Control:** * **Forward:** The web command shifts the PID "target angle" slightly forward, causing the robot to move to catch its balance.
    * **Stop:** Resets the target angle to the absolute vertical position.

---

## Development Environment

* **Language:** MicroPython
* **IDE:** Thonny
* **Firmware:** Raspberry Pi Pico W UF2 with uasyncio support

## Media

<p align="center">
  <img src="Photos of Robot/Robot_two.png" width="600" title="Balancing Robot Project">
</p>
