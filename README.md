# 🤖 NEXUS — Real-Time IoT Teleoperated Rover & Cloud Telemetry System

This repository contains the embedded firmware source code and web-based control interface (**MECH-OS**) developed for our IoT robotics project in the **GARUDA Operation Challenge** (Internet of Things Course, Electrical Engineering — Universitas Maritim Raja Ali Haji).

## 📂 Repository Structure

* **`robot_controller.ino`** — Main firmware built on **Dual-Core ESP32 (FreeRTOS)** handling L298N motor control, a 2-DOF gripper mechanism with active holding torque, MQTT (QoS 0) communication, automated mission reporting to Firebase, non-contact infrared temperature sensing (MLX90614), DS3231 RTC synchronization, OLED status display, and MicroSD CSV data logging.
* **`esp32_cam_stream.ino`** — Real-time video streaming firmware powered by **ESP32-CAM** (720p HD) featuring LED flash control and image quality configuration for live arena visual monitoring.
* **`index.html`** — **MECH-OS Web Dashboard** interface for real-time rover navigation, gripper torque adjustment, live sensor telemetry monitoring, live camera streaming with screen-only zoom controls, and CSV log downloads from the MicroSD card.
* **`README.md`** — Project documentation detailing system architecture, repository structure, core features, and hardware specifications.

## ⚙️ System Architecture & Key Features

* **Dual-Core Processing (FreeRTOS):** Separates high-frequency motor and servo PWM actuation (Core 1) from WiFi, MQTT, and HTTP networking tasks (Core 0) to eliminate control lag during remote operation.
* **Low-Latency Control & Telemetry:** Utilizes the **EMQX MQTT broker (QoS 0)** with an automated 1.8-second watchdog failsafe and command token authentication.
* **Automated Hotspot & Mission Reporting:** Detects thermal hotspots ($\ge 45^\circ\text{C}$) via the MLX90614 infrared sensor and automatically transmits mission alerts to **Firebase Realtime Database**.
* **Onboard Data Logging & Local Web Server:** Logs timestamped sensor readings onto a MicroSD card in `.csv` format, accessible and downloadable directly via the ESP32 local HTTP server (Port 8080).

## 🛠️ Hardware Components

* **Microcontrollers:** ESP32 DevKit & ESP32-CAM (AI-Thinker)
* **Actuators:** L298N Motor Driver, 4x DC Gearbox Motors, 2x Servo Motors (Lifting Arm & Gripper)
* **Sensors & Modules:** MLX90614 (IR Temperature Sensor), DS3231 (RTC), SSD1306 OLED Display (I2C), MicroSD Card Module (SPI)
* **Power Supply:** 18650 Li-ion Battery Pack with Dedicated Step-Down Buck Converters

## 🚀 Quick Start

1. **Firmware Setup (`robot_controller.ino` & `esp32_cam_stream.ino`):**
   * Flash `robot_controller.ino` to the main ESP32 DevKit and `esp32_cam_stream.ino` to the ESP32-CAM module using Arduino IDE.
   * On first boot, connect to the WiFi access point **`NEXUS_BOT_SETUP`** (password: `12080517`) to configure your local WiFi credentials via the captive portal.
2. **Dashboard Control (`index.html`):**
   * Open the deployed GitHub Pages dashboard (`index.html`), ensure the MQTT topic (`nexus/nx-94b2/#`) and authentication token match your firmware configuration, and enter the ESP32-CAM IP address for live video streaming.
