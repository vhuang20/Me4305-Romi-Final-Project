# ME4305 Romi Robot Final Project

**Project:** Autonomous Romi time trial  
**Team:** Jeffrey Yang and Vincent Huang

This project involved assembling, wiring, programming, and testing a Pololu Romi robot to navigate a game track. The robot uses line sensors, wheel encoders, an inertial measurement unit (IMU), and bump sensors to guide its motion through different sections of the course.

<img width="1345" height="505" alt="Screenshot 2026-12-17 at 5 14 00 PM" src="https://github.com/user-attachments/assets/572453b6-002c-49d5-9b23-5d17ef1ce997" />

## Table of Contents

- [Introduction](#introduction)
- [Mechanical and Electrical Design](#mechanical-and-electrical-design)
  - [Design Overview](#design-overview)
  - [Hardware Components](#hardware-components)
  - [Wiring and Assembly](#wiring-and-assembly)
- [Software and Control Implementation](#software-and-control-implementation)
  - [Software Overview](#software-overview)
  - [Programming Language and Libraries](#programming-language-and-libraries)
  - [Classes and Modules](#classes-and-modules)
  - [Control System Overview](#control-system-overview)
  - [State Machine and Task Flow](#state-machine-and-task-flow)
- [Challenges](#challenges)
- [Results](#results)

## Introduction

The goal of the Romi time-trial project was to develop an autonomous robot capable of navigating a course that combines line following with discrete maneuvers. The robot must respond to track features and sensor measurements while completing tasks such as changing lanes, interacting with a wall, and moving a cup.

Our main objectives were to:

- Follow the track using feedback from a reflectance sensor array.
- Use encoder feedback to control the speed of each wheel.
- Combine line sensing, IMU heading measurements, and bump detection to navigate the garage.
- Develop a repeatable sequence of maneuvers that can be adjusted through testing.

## Mechanical and Electrical Design

### Design Overview

The robot is based on a two-wheeled Pololu Romi chassis. A reflectance sensor array mounted at the front reads the track, while two bumper assemblies detect contact with the garage wall. A BNO055 IMU provides orientation feedback, and encoders measure wheel motion. An STM32 Nucleo board processes the sensor data and controls the motors.

### Hardware Components

| Component | Purpose |
| --- | --- |
| Pololu Romi chassis and 4.5 V motors | Differential-drive mobile platform |
| NUCLEO-L476RG | Microcontroller board used to run the robot's control program |
| QTRX-HD-15A reflectance sensor array | Detects the track and provides line-position measurements |
| BNO055 IMU | Provides heading and angular-rate measurements for maneuvers |
| Left and right bumper assemblies | Detect contact with the garage wall |
| Wheel encoders | Measure wheel position and speed |
| Six AA batteries | Provide power to the robot |
| Voltage divider attachment | Supports voltage measurement |

### Wiring and Assembly

The sensor array, IMU, bumpers, motor drivers, and encoders connect to the Nucleo board. The wiring reference below shows the project's connections.

<img width="1022" height="990" alt="image" src="https://github.com/user-attachments/assets/a90d6299-7f9d-47b9-8eed-f5eea4e31a0c" />

The front-mounted sensor array reads the track before the center of the robot reaches a feature. This offset is considered when positioning the robot at the intersection for the cup maneuver. The front bumpers provide contact feedback for the garage wall.

## Software and Control Implementation

### Software Overview

The robot is programmed in MicroPython. Its main program initializes the motors, encoders, IMU, line sensor, controllers, and shared variables. A cooperative scheduler runs the motor, user-interface, and line-control tasks at their assigned periods.

The line-control task manages line following and maneuver transitions, while the motor tasks use wheel-speed feedback to command the motors. The garage and cup routines build on these controls to perform the corresponding course tasks. Parameters such as speeds, distances, angles, and detection thresholds can be adjusted as the robot is tested.

### Programming Language and Libraries

- **MicroPython:** Runs the control program on the STM32 Nucleo board.
- **`pyb` and `machine`:** Provide access to pins, timers, and I²C communication.
- **`cotask`:** Schedules the cooperative tasks.
- **`time`, `math`, `array`, and `gc`:** Support timing, calculations, data storage, and memory management.

### Classes and Modules

| Module | Responsibility |
| --- | --- |
| `main.py` | Initializes hardware, shared values, controllers, and scheduled tasks. |
| `motor.py` | Enables and disables a motor and sets its direction and PWM effort. |
| `encoder.py` | Converts encoder counts into wheel position and velocity measurements. |
| `line_sensor.py` | Reads and normalizes the reflectance sensor channels. |
| `taskmotor.py` | Runs each motor's feedback control and updates wheel measurements. |
| `tasklinecontrol.py` | Coordinates line following, lane changing, and maneuver transitions. |
| `taskuser.py` | Handles serial commands, settings, and run status. |
| `discrete_pi.py` and `observer.py` | Provide the wheel-speed controller and motor observer. |
| `BNO055.py` | Communicates with the IMU. |
| `garage.py` and `cup.py` | Implement the garage and cup maneuver sequences. |
| `line_calibration.py` and `imu_calibration.py` | Support sensor calibration. |

### Control System Overview

The line sensor's calibrated readings are used to estimate the line's position relative to the robot. A proportional line-following controller uses that position to adjust the left and right wheel-speed requests. Each motor task then applies closed-loop wheel-speed control using encoder feedback and the motor observer.

For maneuvers away from the line, the code uses wheel measurements to estimate travel distance and IMU heading changes to monitor turns. Bump sensors indicate wall contact. Controller gains, turn angles, travel distances, and detection settings were adjusted through testing.

### State Machine and Task Flow

The intended sequence combines line following with separate maneuver states:

1. Follow the starting line, change lanes, and reacquire the next line.
2. Continue toward the garage and detect the end of the line.
3. Drive forward into the garage, turn toward the wall, and approach until a bumper detects contact.
4. Back away, turn toward the exit, and reacquire the line leading to the intersection.
5. At the intersection, move forward to account for the sensor offset, turn toward the cup, push it, return, and turn back toward the line.
6. Continue along the remaining course, including the loop and reverse finish.

The sequence above describes the course strategy. Individual maneuver settings and completed behavior should be checked against the version of the code used for a particular run.

## Challenges

- **Memory limitations:** Loading the line-control code caused a MicroPython memory-allocation error. Organizing the garage and cup behavior into separate modules and changing the import order helped address startup memory use.
- **Garage alignment:** Small differences in how quickly the wheels reached their requested speeds caused Romi to curve slightly. The turn angle was adjusted during testing to improve its approach to the wall.
- **Track-feature detection:** The line's end and the intersection produced different sensor patterns. Detection thresholds and confirmation times needed adjustment to distinguish the intersection from ordinary line following.
- **Sensor placement:** Because the line sensor is mounted ahead of the robot's center, the robot detects the intersection before it is centered over it. A forward movement was added before the cup turn.

## Results

Testing demonstrated the lane-change and garage-exit sequence, including wall contact, backing away, turning, and reacquiring the exit line. Intersection detection and cup-maneuver parameters were adjusted during development.

Final demonstration times, penalties, and full-course results are not included here because they were not provided with the project files. Add the team's verified results and demonstration video when available.
