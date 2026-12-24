# SolarSync – ESP32 Firmware

## Overview
This firmware controls the SolarSync monitoring system using an ESP32 DevKit V1.

## Main Features
- Battery voltage monitoring.
- Automatic compensation control.
- Manual control through Blynk.
- Wi-Fi connectivity.
- Battery status monitoring.
- Fault detection.
- LED and buzzer indicators.

## Hardware Interfaces
- GPIO34: Main Battery Voltage Sensing.
- GPIO35: Storage Battery Voltage Sensing.
- GPIO18: Compensation Control.
- GPIO19, GPIO25, GPIO26: Status Indicators.

## Technologies
- C/C++
- ESP32
- Arduino IDE
- Blynk IoT
- Wi-Fi Communication
- ADC Voltage Measurement

## Security
Wi-Fi credentials and Blynk authentication tokens must be configured locally and must never be published in this repository.

## Project Status
Firmware documentation for the SolarSync prototype. Hardware integration and complete system validation are still under development.
