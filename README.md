# ME4305 Romi Project Overview
**Project name**: Romi Robot\
**Brief Description**: This project involved assembling, wiring, programming, and testing a Romi Robot for a time trialed challenge. The goeal was for the romi robot to complete the track with efficiency and consistency\
**Team Members**: Jeffrey Yang and Vincent Huang\
<img width="1345" height="505" alt="Screenshot 2026-12-17 at 5 14 00 PM" src="https://github.com/user-attachments/assets/572453b6-002c-49d5-9b23-5d17ef1ce997" />
## Table of Contents
- [Introduction](#introduction)
- [Mechanical and Electrical Design](#mechanical-and-electrical-design)
  - [Design Overview](#design-overview)
  - [Hardware Components](#hardware-components)
  - [Wiring and Assembly](#wiring-and-assembly)
  - [Design](#design)
- [Software and Control Implementation](#software-and-control-implementation)
  - [Software Overview](#software-overview)
  - [Programming Language and Libraries](#programming-language-and-libraries)
  - [Classes](#classes)
  - [Control System Overview](#control-system-overview)
  - [State Machine / Task Flow](#state-machine--task-flow)
- [Challenges](#challenges)
- [Results](#results)

## Introduction
The Romi Time-Trial project focuses on completing the game track using various sensors for feedback and controls. The primary objectives include:
- Developing a robust **line-following algorithm**.
- Ensuring **fast and consistent** lap times.
- Overcoming hardware and software challenges encountered during development.

## Mechanical and Electrical Design

### Design Overview
For the mechanical components of our Romi, we used a line sensor, two bump sensors, and an IMU. The line sensor was securely mounted directly onto the Romi’s chassis, positioned as low as possible without touching the ground to minimize reading errors. The IMU was mounted underneath the front of the chassis, while the bump sensors were attached to the front of the Romi.  
*Romi Robot*

### **Hardware Components:**
- **Motors:** Romi Motor 4.5 V
- **Sensors:** QTRX-HD-15A Reflectance Sensor Array, BNO055 IMU, Bump Sensors, Encoders
- **Microcontroller:** NUCLEO-L476RG (STM32L476RG MCU)
- **Power Supply:** 6 X AA Batteries
- **MISC:** Voltage Divider Attachment (For Voltage reading)

### Wiring and assembly:
<img width="1022" height="990" alt="image" src="https://github.com/user-attachments/assets/a90d6299-7f9d-47b9-8eed-f5eea4e31a0c" />
