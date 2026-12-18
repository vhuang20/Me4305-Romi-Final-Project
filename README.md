# Autonomous Romi Robot | ME 4305 Final Project

**Jeffrey Yang and Vincent Huang**  
**Platform:** Pololu Romi · NUCLEO-L476RG · MicroPython

[View the project repository](https://github.com/vhuang20/Me4305-Romi-Final-Project)

We built and programmed an autonomous differential-drive robot to navigate a time-trial course using line sensing, wheel encoders, an IMU, and bumper switches. Its control software combines continuous wheel-speed feedback with state-based maneuvers for the lane change, garage, cup, loop, and finish.

<img width="1345" height="505" alt="Screenshot 2026-12-17 at 5 14 00 PM" src="https://github.com/user-attachments/assets/572453b6-002c-49d5-9b23-5d17ef1ce997" />

## Contents

- [Project and strategy](#project-and-strategy)
- [Mechanical and electrical design](#mechanical-and-electrical-design)
- [Task structure](#task-structure)
- [Control system and implementation](#control-system-and-implementation)
- [Maneuver sequence](#maneuver-sequence)
- [Testing, results, and limitations](#testing-results-and-limitations)
- [Demonstration videos](#demonstration-videos)

## Project and strategy

The objective was to navigate the course autonomously, in checkpoint order, while completing a lane change, entering a garage and contacting its wall, moving a cup, following a loop, and reversing at the finish. Rather than relying on a single navigation method, the robot selects feedback according to the task: reflectance sensors for the printed line, encoder measurements for wheel motion and distance, the IMU for heading changes, and bumpers for wall contact.

The maneuver sequence follows the track from the starting line through the lane change and garage, then to the cup intersection, CP3, the loop, and the line toward CP7. At the finish, the program uses line-loss and distance checks to start its turn and reverse movement. The strategy and implemented code describe the intended run; the official demonstration outcome is recorded separately below.

## Mechanical and electrical design

Romi uses two independently driven wheels and a front-mounted reflectance array. A BNO055 IMU provides heading information, encoders measure wheel motion, and bumper switches at the front detect the garage wall. Because the line sensors are ahead of the wheel axis, the robot detects a crossing before its turning center reaches it; a short centering movement is included before the cup turn.

| Component | Role |
| --- | --- |
| Pololu Romi chassis and 4.5 V motors | Differential-drive platform |
| STM32 NUCLEO-L476RG | Runs the MicroPython control program |
| QTRX-HD-15A reflectance array | Measures the track beneath the front of the robot |
| Wheel encoders | Measure wheel position and velocity |
| BNO055 IMU | Supplies heading and angular-rate measurements |
| Bumper switches | Detect contact with the garage wall |
| Six AA batteries | Provide robot power |

### Wiring and assembly

<img width="1022" height="990" alt="image" src="https://github.com/user-attachments/assets/a90d6299-7f9d-47b9-8eed-f5eea4e31a0c" />

*Existing wiring image retained from the project README. Confirm connections against the actual robot and the version of the code used for the run.*

## Task structure

The software uses a cooperative priority scheduler. The motor and line-control tasks exchange shared values rather than directly commanding the same motor hardware from several places.

| Task | Period | Priority | Responsibility |
| --- | ---: | ---: | --- |
| Left motor | 10 ms | 2 | Update the left encoder and observer, run wheel-speed feedback, and command the left motor |
| Right motor | 10 ms | 2 | Update the right encoder and observer, run wheel-speed feedback, and command the right motor |
| Line and maneuver control | 20 ms | 1 | Read the line sensor and IMU, manage maneuver states, and set wheel-speed requests |
| User interface | 1 ms | 0 | Handle serial commands and report status |

These are configured scheduler periods; actual timing depends on task execution and cooperative scheduling. The line-control task passes its requests through shared `Cell` values. The garage, cup, loop, and finish modules are coordinated from the maneuver flow rather than being separate scheduled sensor tasks.

**Task diagram:** *[Insert final task diagram here.]*  
*Show task priorities, periods, hardware ownership, and the direction of shared wheel-speed and measurement values.*

## Control system and implementation

### Line sensing and steering

The supplied line-sensor driver averages ten ADC readings for each of 13 configured channels, then normalizes the result using stored black and white calibration values. The line-control code excludes channel 6 from its track calculations. The remaining normalized readings become weights in a centroid calculation using sensor positions spaced 4 mm apart. When the total weight is zero, the centroid is undefined and the control logic handles the loss of line.

The centroid sets a steering correction around the requested base wheel speed. The correction is limited so the forward requests stay within the configured speed range. The essential wheel-request logic in `tasklinecontrol.py` is:

```python
correction = self.kp.value * position
limit = min(base, self.max_speed - base)
correction = max(-limit, min(limit, correction))
self.left_setpoint.value = base - correction
self.right_setpoint.value = base + correction
```

### Wheel-speed feedback

Each motor task updates its encoder and applies a discrete proportional-integral (PI) controller to its wheel-speed request. In the supplied configuration, the PI controller uses the observer's velocity estimate for feedback; the observer is updated using encoder position and the limited motor voltage. The requested voltage is bounded to the configured ±9 V range before conversion to motor effort.

The PI implementation uses a **per-sample** integral gain: it accumulates the error sum without multiplying the sum by the elapsed time. Conditional integration prevents the sum from growing further in the direction of saturation. The configured starting wheel-controller gains are `Kp = 1.2` and `Ki_sample = 0.009`.

**Control block diagram:** *[Insert final line-following and wheel-speed feedback diagram here.]*  
*Show the path from sensor readings and centroid to wheel-speed requests, PI controllers, motors, encoders, and observer feedback.*

### Heading and distance

The BNO055 is initialized in IMUPLUS mode, using accelerometer and gyroscope information. Turn routines accumulate short heading changes while wrapping differences across the 0°/360° boundary. The code compares the magnitude of the accumulated change with an adjustable target; the commanded wheel signs select the turn direction.

Straight maneuvers estimate travel by integrating the average measured wheel speed multiplied by wheel radius. The garage wall approach and cup push/return also include wheel-path-difference correction to reduce unequal travel. These are wheel-based estimates and can be affected by slip or changes in the physical track.

## Maneuver sequence

| Stage | Decision or transition in the supplied code |
| --- | --- |
| Lane change | Follow the initial line, depart using yaw and wheel-motion information, turn back, and reacquire the target line. |
| Garage entry | Detect the end of the line after the lane change, drive a configured distance, turn, and approach the wall. |
| Wall interaction | A bumper press starts the backup; the robot then turns and seeks the exit line. |
| Cup intersection | Detect a wide line pattern using active sensors on both sides; center, turn toward the cup, push, reverse, and turn back. |
| CP3 and loop | Reacquire the line, handle the CP3 corner, and track accumulated heading and distance through the loop. |
| Loop departure | After the configured heading and minimum-distance gates are met, travel a short departure distance and seek the CP5 line. |
| Finish | Follow toward CP7; after a minimum distance and confirmed line loss, turn and reverse a configured distance. |

The configured angles and distances are tuned thresholds, not claims that each physical turn is exactly 90°. For example, loop tracking starts before CP4A; the supplied code uses a 325° accumulated-heading threshold **and** a 1.10 m minimum-distance gate before departure. A 0.22 m departure precedes the search for the CP5 line, with distance and time limits if the line is not found.

The finish routine includes a wheel-difference trim during reverse. Its allowable trim depends on the configured wheel-speed limit; when the reverse request equals that limit, the available trim is zero. Timeouts and line-loss checks stop the run when a maneuver cannot complete under the code's conditions.

**State-transition diagram:** \
<img width="432" height="374" alt="Screenshot 2026-12-17 at 8 23 58 PM" src="https://github.com/user-attachments/assets/32756de9-0ce5-4844-96ed-f6ebc9f36724" />

## Testing, results, and limitations

Development testing established the lane change and the garage exit through the intersection. The team adjusted the turn thresholds and added wheel-path correction after observing that unequal wheel acceleration could cause a slight curve during the wall approach. Intersection detection required tuning because the sensor array did not always classify the crossing consistently.

Memory use was another constraint: MicroPython initially failed while loading the control code. The implementation was reorganized into smaller modules and the import order was adjusted. The front sensor offset also required a centering movement before the cup turn.

**Official run:** *[Add what Romi completed, the run time, and any penalties or remaining limitations.]*  
**Additional evidence:** *[Insert relevant response plots or scheduler profiler snapshots and describe what each demonstrates.]*

## Demonstration videos

**Official run:** *[Insert video link or embed here; describe what Romi completed and what to watch for.]*

**Additional trial:** *[Insert video link here, if available; describe what it shows about repeatability or a specific maneuver.]*
