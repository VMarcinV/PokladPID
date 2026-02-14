# 🚁 STM32 Quadcopter Flight Controller

Embedded flight controller built on **STM32F103C8T6** with real-time PID stabilization, Kalman-based angle estimation, and wireless control via **NRF24L01+**.

---

## 🛠️ Hardware Used

### 🔹 STM32F103C8T6

* Main microcontroller
* Handles IMU processing, PID loops, radio communication, and PWM generation
* Provides real-time performance required for flight stabilization

---

### 🔹 MPU6050 (IMU)

* 3-axis accelerometer + 3-axis gyroscope
* Provides angle and angular velocity data
* Uses Kalman filtering for stable angle estimation
* Includes startup calibration for drift compensation

---

### 🔹 NRF24L01+ (2.4 GHz Radio Module)

* Receives control signals from a custom transmitter
* Interrupt-driven packet handling via IRQ pin
* Transfers throttle, pitch, roll, and yaw commands

---

### 🔹 ESC (Electronic Speed Controllers)

* Controlled via PWM (1000–2000 µs)
* Automatically calibrated at startup
* Drive BLDC motors

---

### 🔹 BLDC Motors

* Provide lift and maneuverability
* Controlled through ESCs using STM32 PWM outputs

---

## 🎛️ Features

* Real-time IMU reading and Kalman-based angle estimation
* Gyroscope and angle calibration on startup
* Automatic ESC calibration (max → min PWM)
* Wireless control via NRF24L01+
* Three-axis PID stabilization:

  * Pitch (X)
  * Roll (Y)
  * Yaw (Z)
* Motor mixer for quadcopter **X-configuration**
* PWM output for four motors (TIM1 CH1–CH4)
* Safety clamping of PWM values (1000–2000 µs)
* Modular code structure for easy tuning and expansion

---

## 🚀 How It Works

### 1️⃣ Startup

* IMU calibration using **2000 samples**
* ESC calibration by sending maximum and minimum PWM signals

### 2️⃣ Main Loop

* Reads radio commands from the NRF24L01+
* Reads IMU data from the MPU6050
* Computes PID corrections for pitch, roll, and yaw
* Mixes PID outputs with throttle to generate motor signals
* Sends PWM signals to all four ESCs

### 3️⃣ Flight

* The system stabilizes the quadcopter in real time
* Responds to pitch, roll, yaw, and throttle commands from the transmitter

---

## 🎯 Project Goals

* Build a complete embedded flight controller
* Integrate multiple communication protocols:

  * I2C (IMU)
  * SPI (NRF24L01+)
  * PWM (ESC control)
  * UART (debugging)
* Implement real-time PID stabilization
* Work with IMU sensors and filtering algorithms
* Create a functional quadcopter control system as part of an engineering thesis

---

## 📌 Summary

This project demonstrates a fully custom quadcopter flight controller built from scratch using STM32.
It combines real-time control theory, sensor fusion (Kalman filter), wireless communication, and embedded systems engineering into a complete, functional UAV stabilization system.
📸 Project Photos
![20241221_092614](https://github.com/user-attachments/assets/1b5cbb8a-aba8-434b-9124-5e7a080657df)

