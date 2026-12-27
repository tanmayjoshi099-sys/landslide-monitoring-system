# Landslide Monitoring System (ESP32)

Continuous monitoring of a landslide risk zone so authorities can track minute, gradual changes in slope conditions and act early — not just an instant alarm.

Final-year B.E. E&TC project at APCOER, Pune. Selected for i2i Phase 3 Mentorship (Jan 2027).

## What it does

An ESP32 node reads slope-condition sensors every 2 seconds, computes a risk index on-device, and posts the readings over HTTP to a local dashboard for live charts and trend tracking.

## Hardware

- ESP32 DevKit (WROOM-32)
- Capacitive soil moisture sensor (ADC1, GPIO34)
- SW-420 vibration sensor
- MPU6050 IMU (tilt, I2C)
- BME280 (temperature/humidity/pressure) and VL53L1X (displacement) — integration in progress
- 5 V / 1 A USB supply; ESP32 onboard regulator provides the 3.3 V rail

## Software

- `landslide_monitoring_esp32.ino` — main firmware: sensor reading, calibration, risk calculation, Wi-Fi + HTTP posting to the dashboard (C++ / Arduino framework)
- `freertos_risk_engine_demo.ino` — FreeRTOS task-based version of the risk engine

Dashboard backend: Python. Front end: HTML/CSS/JavaScript with live charts.

## Setup

1. Install the ESP32 board package in Arduino IDE.
2. Install libraries: Adafruit MPU6050, Adafruit Unified Sensor, Adafruit BME280, Adafruit VL53L1X.
3. In the sketch, set `WIFI_SSID` and `WIFI_PASSWORD` (2.4 GHz network — ESP32 does not support 5 GHz) and the dashboard server IP.
4. Calibrate the soil sensor wet/dry ADC values for your soil.
5. Upload and open Serial Monitor at 115200 baud.

