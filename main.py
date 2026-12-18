import pyb
from machine import SoftI2C
from pyb import Pin, Timer
import time
import gc
from array import array

# Compile the largest task first, before loading the other modules.
gc.collect()
from taskuser import taskuser
gc.collect()

# Load line and garage modules with garbage collection between imports.
PROJECT_MODE = "lane"
if PROJECT_MODE != "lab09":
    # Compile cup before other task modules, motor objects, and sensors occupy RAM.
    # Garage later reuses the cached module instead of compiling it at startup.
    import cup
    gc.collect()
    import loop
    gc.collect()
    import finish
    gc.collect()
    gc.collect()
    from tasklinecontrol import TaskLine
    gc.collect()
    import garage
    gc.collect()

from motor import MotorDriver
from encoder import Encoder
from taskmotor import taskmotor
from cell import Cell
import cotask
from discrete_pi import DiscretePI as ClosedLoop
from discrete_pi_check import run_checks
PI_CHECKS_PASSED = run_checks()  # No motors/drivers created yet.
del run_checks
gc.collect()
from observer import MotorObserver, TS
# True for Lab 0x09 motor tests; False restores the line/IMU application.
# "lab09": isolated response tests; "line": follow; "lane": lane switching.
assert PROJECT_MODE in ("lab09", "line", "lane"), "Invalid PROJECT_MODE"
LAB09_BASELINE = PROJECT_MODE == "lab09"

if not LAB09_BASELINE:
    from line_calibration import load_calibration
    from line_sensor import LineSensor
    from BNO055 import BNO055
    from imu_calibration import startup_calibration

TEST_DURATION = 2.0
MOTOR_PERIOD = 10  # milliseconds
assert abs(MOTOR_PERIOD / 1000 - TS) < 1e-9, "Redesign observer if period changes"
MAX_SAMPLES = (int(TEST_DURATION * 1000 / MOTOR_PERIOD) + 20) if LAB09_BASELINE else 0

def sample_buffer():
    gc.collect()
    return Cell(array("f", (0.0 for _ in range(MAX_SAMPLES))))

left_count = Cell(0)
right_count = Cell(0)

KP = Cell(1.2)
KI = Cell(0.009)  # Ki_sample = previous 0.9 * nominal Ts 0.01 
KP_LINE = Cell(0.0)
VELOCITY_SETPOINT = Cell(0.0)
RIGHT_SETPOINT = Cell(0.0)
LEFT_SETPOINT = Cell(0.0)
centroid = Cell(0.0)
base_speed = Cell(0.0)
left_speed = Cell(0.0)   # Measured wheel angular speed, rad/s
right_speed = Cell(0.0)

left_effort = sample_buffer()
right_effort = sample_buffer()
pwm_tim = Timer(2, freq=20000)  # 20 kHz PWM frequency
left_wheel = MotorDriver(pyb.Pin.cpu.A15, pyb.Pin.cpu.A10, pyb.Pin.cpu.A2, pwm_tim, 1)
right_wheel = MotorDriver(pyb.Pin.cpu.B3, pyb.Pin.cpu.B4, pyb.Pin.cpu.B5, pwm_tim, 2)
right_enc = Encoder(3, pyb.Pin.cpu.C6, pyb.Pin.cpu.C7)
left_enc = Encoder(1, pyb.Pin.cpu.A8, pyb.Pin.cpu.A9)

left_test_active = Cell(False)
right_test_active = Cell(False)
line_menu_active = Cell(False)
follow_active = Cell(False)

left_vel = sample_buffer()
left_time = sample_buffer()
left_pos = sample_buffer()

right_vel = sample_buffer()
right_time = sample_buffer()
right_pos = sample_buffer()

left_observed = sample_buffer()
right_observed = sample_buffer()
left_observer = MotorObserver()
right_observer = MotorObserver()

left_controller = ClosedLoop(KP, -9, 9, KI)
right_controller = ClosedLoop(KP, -9, 9, KI)

left_motor = taskmotor(left_wheel, left_enc, left_test_active,
                       left_vel, left_time, left_pos,left_controller, 9,VELOCITY_SETPOINT,left_effort, left_count, TEST_DURATION, LEFT_SETPOINT, follow_active, measured_velocity=left_speed, observer=left_observer, observed_list=left_observed)
right_motor = taskmotor(right_wheel, right_enc, right_test_active,
                        right_vel, right_time, right_pos,right_controller, 9, VELOCITY_SETPOINT, right_effort, right_count, TEST_DURATION, RIGHT_SETPOINT, follow_active, measured_velocity=right_speed, observer=right_observer, observed_list=right_observed)

user = taskuser(left_test_active, right_test_active,
                left_vel, left_time, left_pos,
                right_vel, right_time, right_pos, KP,KI,VELOCITY_SETPOINT, left_effort,right_effort, left_count, right_count, line_menu_active,
                KP_LINE, LEFT_SETPOINT, RIGHT_SETPOINT, centroid, follow_active, base_speed, left_observed, right_observed)

left_motor.use_observer_feedback = True
right_motor.use_observer_feedback = True
user.pi_checks_passed = PI_CHECKS_PASSED
user.motor_tasks = (left_motor, right_motor)
user.response_tests_enabled = LAB09_BASELINE

left_task = cotask.Task(left_motor.run_trial(), name="Task 1", priority=2, profile=True, period=MOTOR_PERIOD)
right_task = cotask.Task(right_motor.run_trial(), name="Task 2", priority=2, profile=True, period=MOTOR_PERIOD)
user_task = cotask.Task(user.run(), name="Task 3", priority=0, profile=True, period=1)
user.motor_scheduler_tasks = (left_task, right_task)
cotask.task_list.append(left_task)
cotask.task_list.append(right_task)
cotask.task_list.append(user_task)

def main():

    FORCE_IMU_CALIBRATION = False

    IMU_MOUNTING = "+x forward, +y Left, +z up"

    IMU_MODE = 0x08       # IMUPLUS: accelerometer + gyroscope
    IMU_UNITS = 0x00      # Euler: degrees; gyro: degrees/second
    IMU_AXIS_MAP = 0x24   # X->X, Y->Y, Z->Z
    IMU_AXIS_SIGN = 0x00  # No sensor-axis sign inversions

    follow_active.value = False
    left_test_active.value = False
    right_test_active.value = False
    left_wheel.disable()
    right_wheel.disable()

    try:
        if LAB09_BASELINE:
            print("Lab09 STEP6: discrete PI; observer feedback; Ki_sample=0.009.")
        else:
            i2c = SoftI2C(
                sda=Pin.cpu.B14,
                scl=Pin.cpu.B13,
                freq=100000,
                timeout=50000
            )

            time.sleep_ms(700)

            devices = i2c.scan()
            print("I2C addresses:", [hex(address) for address in devices])
            imu = BNO055(i2c)

            if imu.DEV_ADDR not in devices:
                raise RuntimeError("BNO055 not detected at 0x28")

            i2c.writeto_mem(imu.DEV_ADDR, 0x07, b"\x00")
            chip_id = i2c.readfrom_mem(imu.DEV_ADDR, 0x00, 1)[0]

            if chip_id != 0xA0:
                raise RuntimeError("Incorrect BNO055 chip ID")

            imu.set_mode(0x00)
            time.sleep_ms(25)

            if FORCE_IMU_CALIBRATION:
                i2c.writeto_mem(imu.DEV_ADDR, 0x3F, b"\x20")
                time.sleep_ms(1000)

                i2c.writeto_mem(imu.DEV_ADDR, 0x07, b"\x00")

                chip_id = i2c.readfrom_mem(imu.DEV_ADDR, 0x00, 1)[0]
                if chip_id != 0xA0:
                    raise RuntimeError("BNO055 did not restart correctly")

                imu.set_mode(0x00)
                time.sleep_ms(25)

            i2c.writeto_mem(imu.DEV_ADDR, 0x3E, b"\x00")
            time.sleep_ms(10)
            i2c.writeto_mem(imu.DEV_ADDR, 0x3B, bytes([IMU_UNITS]))
            i2c.writeto_mem(imu.DEV_ADDR, 0x41, bytes([IMU_AXIS_MAP]))
            i2c.writeto_mem(imu.DEV_ADDR, 0x42, bytes([IMU_AXIS_SIGN]))

            imu.set_mode(IMU_MODE)
            time.sleep_ms(25)

            print("BNO055 initialized on SDA=PB14, SCL=PB13.")

            imu_configuration = {
                "sensor": "romi_imu_1",
                "mode": IMU_MODE,
                "units": IMU_UNITS,
                "axis_map": IMU_AXIS_MAP,
                "axis_sign": IMU_AXIS_SIGN,
                "mounting": IMU_MOUNTING
            }

            startup_calibration(
                imu,
                imu_configuration,
                filename="imu_calibration.json",
                force=FORCE_IMU_CALIBRATION
            )

            print("IMU calibration setup complete.")
            print("Euler angles [deg]:", imu.euler())
            print("Gyro X/Y/Z [deg/s]:", imu.angular_velocity())

            sensor = LineSensor()
            time.sleep_ms(10)

            calibration = load_calibration(
                "line_calibration.json",
                sensor.channels,
                100
            )

            sensor.black = calibration["black"]
            sensor.white = calibration["white"]
            print("Line calibration loaded.")
            print("Normalized line readings:", sensor.read_normalized())


            gc.collect()
            gc.collect()
            line_controller = TaskLine(
                sensor=sensor,
                kp=KP_LINE,
                left_setpoint=LEFT_SETPOINT,
                right_setpoint=RIGHT_SETPOINT,
                centroid=centroid,
                duration=60.0,
                follow_active=follow_active,
                base_speed=base_speed,
                max_duration=65,
                imu=imu,
                yaw_test=False,      # Enable only for the separate heading/yaw test.
                kp_yaw=1.3  ,          # Initial yaw gain; tune on the robot.
                yaw_request=0.5,     # Departure turn-rate magnitude, rad/s; tune on track.
                yaw_duration=15.0,  # Timeout if the heading target is not reached.
                target_heading=1.57079632679,  # Used only when yaw_test=True.
                departure_test=False, # True with lane_change=False restores Step 5 test.
                lane_change=(PROJECT_MODE == "lane"),
                left_speed=left_speed,
                right_speed=right_speed,
                wheel_radius=0.035,   # Metres: verify against your wheel radius.
                lane_spacing=0.200,  # Metres: verify track is printed at 1:1 scale.
                lane_direction=-1,    # +1 left, -1 right.
                departure_delay=1.0, # Seconds of initial line following.
                departure_timeout=10.0,
                max_heading=0.6,     # Radians (~34 deg); same limit as successful Step 5.
                turnback_timeout=8.0,
                white_threshold=0.02, # Starter thresholds: verify on actual track.
                line_threshold=0.05,
                black_thresholds=[0.70] * 13, # One threshold per channel; tune individually.
                clear_time=0.15,     # Continuous white before target detection is allowed.
                capture_time=0.06    # Continuous target-line detection before handoff.
            )

            user.line_controller = line_controller

            cotask.task_list.append(
                cotask.Task(
                    line_controller.run(),
                    name="Task 4",
                    priority=1,
                    profile=True,
                    period=20
                )
            )

        # All startup configuration/calibration is finished.
        gc.collect()

        while True:
            cotask.task_list.pri_sched()

    except KeyboardInterrupt:
        print("Program stopped.")

    finally:
        # Disable motors after cancellation or any other error.
        left_controller.reset()
        right_controller.reset()
        follow_active.value = False
        left_test_active.value = False
        right_test_active.value = False
        LEFT_SETPOINT.value = 0.0
        RIGHT_SETPOINT.value = 0.0
        left_wheel.disable()
        right_wheel.disable()

if __name__ == "__main__":
    gc.collect()
    main()
    print(cotask.task_list.profile())
