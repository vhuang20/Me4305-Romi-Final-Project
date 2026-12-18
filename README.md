# ME 4305 Romi Robot

**Jeffrey Yang and Vincent Huang**

MicroPython firmware for an autonomous, differential-drive Pololu Romi. The robot uses a reflectance array, wheel encoders, an IMU, and bump sensors to follow a course, navigate a garage, interact with a cup, traverse a loop, and reverse at the finish.

The accompanying `index.md` contains the project portfolio: the design, strategy, task structure, control system, and spaces for results and videos.

## Hardware and software

- Pololu Romi chassis, two motors with encoders, motor driver, and battery supply
- STM32 NUCLEO-L476RG running a compatible MicroPython build with the `pyb` module
- QTRX-HD-15A reflectance array; the supplied driver reads 13 channels
- BNO055 IMU and left/right bumper assemblies
- USB serial terminal such as PuTTY for configuration and testing
- The project's `cotask.py` cooperative scheduler, available on the board's MicroPython import path

The firmware assumes the pin assignments in `main.py`, `line_sensor.py`, and `garage.py`. Check the actual wiring and supply voltages before powering a different robot. Channel 6 is read by the driver but excluded from the line-control calculations in the supplied code.

## Main files

| Files | Purpose |
| --- | --- |
| `main.py`, `boot.py` | Startup configuration, hardware initialization, and scheduler setup |
| `taskuser.py`, `taskmotor.py`, `tasklinecontrol.py` | User interface, wheel-control tasks, and line/maneuver coordination |
| `garage.py`, `cup.py`, `loop.py`, `finish.py` | Course maneuvers and transitions |
| `motor.py`, `encoder.py`, `line_sensor.py`, `BNO055.py` | Motor and sensor drivers |
| `discrete_pi.py`, `discrete_pi_check.py`, `observer.py` | Wheel-speed controller, startup checks, and motor observer |
| `line_calibration.py`, `imu_calibration.py`, `cell.py` | Calibration helpers and shared-value container |
| `cotask.py` | Cooperative scheduler required by the firmware |
| `PC_auto_plotter.py`, `sensor_bar_graph.py`, `sensor_test.py` | Testing and visualization utilities |

## Set up the firmware

1. Flash a compatible MicroPython build for the NUCLEO-L476RG and connect to its USB serial interface. Confirm that the hardware is wired to the pins expected by the code.
2. Copy the firmware modules and `cotask.py` to the board's filesystem, using the names imported by `main.py`. The application expects the modules to be importable and its calibration files to be accessible from the working directory. When using files downloaded with duplicate-name suffixes such as `(9)`, rename them to the actual module names before copying.
3. Add a valid `line_calibration.json` for the robot's sensor array and track. It must contain `channels`, `black`, and `white` lists in the driver's 13-channel order; `main.py` requests a minimum black/white ADC span of 100 for every channel. The helper `line_calibration.py` validates the data. Missing or invalid line calibration prevents startup.
4. Supply a compatible `imu_calibration.json` if one is available. Otherwise, startup requests a fresh gyro and accelerometer calibration, prompts for stillness and six orientations, and saves the resulting profile. Follow the serial prompts with the motors disabled.
5. Check `PROJECT_MODE` in `main.py`. The supplied course configuration sets it to `"lane"`; `"line"` and `"lab09"` select other modes. Speeds, thresholds, angles, and distances are adjustable in the control and maneuver files and should be tuned for the actual robot and track.

`cotask.py` is imported by the firmware but was not included among the source files used to prepare these instructions; obtain the scheduler used by the project or course if it is not already on the board. The calibration JSON files must match the robot and sensor configuration rather than being assumed valid for another setup.

## Start a run

1. Connect to the board's MicroPython USB serial port in a terminal and reset the board. Confirm that the PI checks, IMU initialization, and calibration setup complete and that the menu appears. The supplied `boot.py` does not explicitly configure USB mode; startup behavior depends on the installed MicroPython build.
2. Enter `o` to open the line-sensing control menu.
3. Set the **line-following proportional gain** with `p`, the **base wheel speed** with `s`, and the **verified maximum wheel speed** with `v`, following the prompts. Use positive gains and a positive base speed below the speed limit. These line-menu settings start at zero in the supplied program and must be set before a run.
4. Press `f` to start. The blue user button can also start from the idle line menu after its release/press is recognized. Press `x` to stop the motors; `e` exits the line-sensing menu.

First check wheel directions with the wheels lifted, then test on the track with someone tending the robot. For an untethered trial, use the user button or a separately configured wireless serial connection; USB serial is tethered.

## Troubleshooting

- **IMU not detected:** Check its power, ground, SDA/SCL connections, and the `0x28` I²C address expected by `main.py`.
- **Line calibration error:** Check that `line_calibration.json` exists, that channel order and list lengths match the driver, and that each raw black/white pair meets the required span.
- **Memory allocation error:** Check that all modules match the intended firmware version. The import order and garbage collection in `main.py` are intended to reduce startup memory pressure.
- **Romi stops during a maneuver:** Read the `Line stopped:` status in the serial terminal. Maneuver timeouts, line-loss checks, and sensor failures can stop the run.

## Project page and results

See `index.md` for the project write-up. The official demonstration result, figures, and video links can be added there when available.
