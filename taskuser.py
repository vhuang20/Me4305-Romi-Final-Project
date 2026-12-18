import gc
import pyb
import cotask
from utime import ticks_ms, ticks_add, ticks_diff

STARTUP_PATCH = "quiet-start-v1"
PATCH_VERSION = "step6-discrete-pi-v1"
from math import isfinite

class taskuser:
    S0_INIT = 0
    S1_IDLE = 1
    S2_HELP = 2
    S3_LEFT = 3
    S4_RIGHT = 4
    S5_EXIT = 5
    S6_PRINT = 6
    S7_INTEGRAL = 7
    S8_PROPORTIONAL = 8
    S9_SETPOINT = 9
    S10_LINE_MENU = 10
    S11_LINE_FOLLOW = 11
    S12_LINE_PRINT = 12
    S13_ARM_TEST = 13

    help_menu = ("+------------------------------------------------------------------------------+\n"
                +"| ME 4305 Romi Tuning Interface Help Menu                                      |\n"
                +"+-----+------------------------------------------------------------------------+\n"
                +"| h/H | Print help menu                                                        |\n"
                +"| i/I | Enter the wheel K_I value (0 for proportional-only control)             |\n"
                +"| b/B | Lab09: both wheels forward, log LEFT (observer v1)                      |\n"
                +"| v/V | STEP6: select OBSERVER feedback for both motor tests (at rest)         |\n"
                +"| g/G | Original feedback unavailable in this Step6 checkpoint        |\n"
                +"| l/L | Trigger step response sequence on left motor and print results         |\n"
                +"| r/R | Trigger step response sequence on right motor and print results        |\n"
                +"| p/P | Enter the K_P value for the next closed loop test                      |\n"
                +"| s/S | Enter the velocity setpoint                                            |\n"
                +"| t/T | Print timing profile and observer sample intervals                     |\n"
                +"| x/X | Stop both motors                                                       |\n"
                +"| e/E | Exit program                                                           |\n"
                +"| o/O | Open Line Sensing Control Menu                                         |\n"
                +"+-----+------------------------------------------------------------------------+\n"
                )

    control_menu = ("+------------------------------------------------------------------------------+\n"
                    +"|Line Sensing Control Menu                                                     |\n"
                    +"+-----+------------------------------------------------------------------------+\n"
                    +"| p/P | Change K_P Value                                                       |\n"
                    +"| s/S | Change Setpoint Value                                                  |\n"
                    +"| v/V | Set verified maximum wheel speed [rad/s]                                |\n"
                    +"| c/C | Collect a finite line-following dataset                                 |\n"
                    +"| x/X | Stop both motors                                                       |\n"
                    +"| f/F | Follow Line                                                            |\n"
                    +"| e/E | Exit Line Sensing Control Menu                                         |\n"
                    +"+-----+------------------------------------------------------------------------+\n"
                        )

    ser = pyb.USB_VCP()

    def __init__(self, left_test_active, right_test_active,
                 left_vel, left_time, left_pos,
                 right_vel, right_time, right_pos, kp, ki,
                 setpoint,left_eff,right_eff, left_count, right_count, line_menu_active, Kp_line, left_setpoint_line, right_setpoint_line, centroid, follow_active,base_speed, left_observed, right_observed):

        self.left_observed = left_observed
        self.right_observed = right_observed
        self.observed_list = left_observed
        self.motor_tasks = ()
        self.pi_checks_passed = False
        self.response_tests_enabled = False
        self.motor_scheduler_tasks = ()
        self.test_profile = None
        self.capture_test_profile = False
        self.arm_deadline = 0
        self.state = self.S0_INIT
        self.left_test_active = left_test_active
        self.right_test_active = right_test_active

        self.left_vel = left_vel
        self.left_time = left_time
        self.left_pos = left_pos

        self.right_vel = right_vel
        self.right_time = right_time
        self.right_pos = right_pos

        self.velocity_list = left_vel
        self.time_list = left_time
        self.position_list = left_pos
        self.eff_list = left_eff
        self.print_index = 0

        self.kp = kp
        self.ki = ki
        self.kp_line = Kp_line
        self.left_setpoint_line = left_setpoint_line
        self.right_setpoint_line = right_setpoint_line
        self.centroid = centroid
        self.setpoint = setpoint
        self.left_eff = left_eff
        self.right_eff = right_eff
        self.left_count = left_count
        self.right_count = right_count
        self.count = left_count

        self.line_menu_active = line_menu_active
        self.follow_active = follow_active
        self.base_speed = base_speed
        self.line_controller = None  # Connected after startup calibration
        self.edit_speed_limit = False

    def run(self):
        char_buf = []
        digits = set(map(str, range(10)))
        term = {"\r", "\n"}
        done = False
        # Blue USER button substitutes for f only while the line menu is idle.
        # A stable release is required before a stable press can start a run.
        button = pyb.Switch()
        button_candidate = False
        button_changed = ticks_ms()
        button_ready = False
        while True:
            char_in = None
            if self.ser.any():
                raw = self.ser.read(1)
                if raw:
                    char_in = raw.decode()

            if self.state == self.S10_LINE_MENU:
                now = ticks_ms()
                pressed = bool(button())
                if pressed != button_candidate:
                    button_candidate = pressed
                    button_changed = now
                elif ticks_diff(now, button_changed) >= 60:
                    if not pressed:
                        button_ready = True
                    elif button_ready and char_in is None:
                        button_ready = False
                        char_in = 'f'
            else:
                button_ready = False
                button_candidate = bool(button())
                button_changed = ticks_ms()

            if char_in in {"x", "X"}:
                if self.capture_test_profile:
                    self.test_profile = None
                    self.capture_test_profile = False
                self.follow_active.value = False
                self.left_test_active.value = False
                self.right_test_active.value = False
                self.left_setpoint_line.value = 0.0
                self.right_setpoint_line.value = 0.0
                char_buf = []
                done = False
                self.edit_speed_limit = False
                if self.state not in (self.S11_LINE_FOLLOW, self.S12_LINE_PRINT):
                    self.state = (self.S10_LINE_MENU if self.line_menu_active.value
                                  else self.S1_IDLE)
                    print("Stopped. Waiting For Input >>>")
                char_in = None

            if char_in in {"e", "E"} and self.state not in (
                    self.S1_IDLE, self.S10_LINE_MENU):
                self.follow_active.value = False
                self.left_test_active.value = False
                self.right_test_active.value = False
                print("Exiting Program")
                raise KeyboardInterrupt

            if self.state == self.S0_INIT:
                print(self.help_menu)
                self.state = self.S1_IDLE
                print("Waiting For Input >>>")

            elif self.state == self.S1_IDLE:
                if char_in is not None:
                    if char_in in {"h", "H"}:
                        self.state = self.S2_HELP

                    elif char_in in {"v", "V", "g", "G"}:
                        enabled = char_in in {"v", "V"}
                        if not enabled:
                            print("Step6 requires observer feedback; restore Step5 for original PI")
                        elif (self.left_test_active.value or self.right_test_active.value
                                or self.follow_active.value):
                            print("Stop both motors before changing feedback")
                        elif len(self.motor_tasks) != 2 or any(
                                not hasattr(m, "use_observer_feedback")
                                or (enabled and m.observer is None)
                                for m in self.motor_tasks):
                            print("Feedback selection unavailable; install Step5 motor task")
                        else:
                            for motor_task in self.motor_tasks:
                                motor_task.use_observer_feedback = enabled
                            print("Feedback mode = OBSERVER" if enabled else
                                  "Feedback mode = ORIGINAL")
                        print("Waiting For Input >>>")

                    elif char_in in {"t", "T"}:
                        print("Timing profile start")
                        if self.test_profile is not None:
                            print("Saved BOTH-wheel test profile; captured before CSV output")
                            print("Task 1/2 reset before run; Task 3 remains cumulative")
                            print(self.test_profile)
                        else:
                            print("No saved BOTH-wheel test profile; run b first")
                        self.print_observer_status()
                        print("Timing profile end")
                        print("Waiting For Input >>>")

                    elif char_in in {"i", "I"}:
                        self.state = self.S7_INTEGRAL
                        print("Enter per-sample ki (0 for P-only): ")

                    elif char_in in {"b", "B", "l", "L", "r", "R"} and not self.response_tests_enabled:
                        print('Response logging disabled in project mode; set PROJECT_MODE="lab09" and reset')
                        print("Waiting For Input >>>")

                    elif char_in in {"b", "B"}:
                        if (not self.pi_checks_passed or len(self.motor_tasks) != 2
                                or any(not m.use_observer_feedback or m.observer is None
                                       for m in self.motor_tasks)):
                            print("Step6 checks failed or observer feedback unavailable; reset board")
                            print("Waiting For Input >>>")
                        elif self.setpoint.value <= 0 or self.kp.value <= 0:
                            print("Set positive Kp and forward setpoint before baseline")
                            print("Waiting For Input >>>")
                        else:
                            self.follow_active.value = False
                            self.velocity_list = self.left_vel
                            self.time_list = self.left_time
                            self.position_list = self.left_pos
                            self.eff_list = self.left_eff
                            self.count = self.left_count
                            self.observed_list = self.left_observed
                            print("Lab09 observer v1: BOTH wheels; selected motor LEFT")
                            print("Setpoint =", self.setpoint.value)
                            print("Kp =", self.kp.value)
                            print("Ki_sample =", self.ki.value)
                            print("Task Period = 10 ms")
                            print("Duration = 2 seconds")
                            print("Battery Voltage Ref = 9v")
                            print("Voltage Limit: -9v to 9v")
                            observer_feedback = self.motor_tasks[0].use_observer_feedback
                            if observer_feedback != self.motor_tasks[1].use_observer_feedback:
                                raise RuntimeError("Motor feedback modes do not match")
                            print("Feedback = observer predicted velocity" if observer_feedback else
                                  "Feedback = finite difference; one encoder update interval")
                            print("Encoder signal = finite difference; no averaging")
                            print("Controller = discrete PI; Ki_sample includes Ts")
                            print("PI numeric checks = PASS")
                            print("Observer = Tuning2; Km=3.65; tau=0.075; Ts=0.01; t_set=0.20; zeta=0.80; s3=-40")
                            print("Observer feedback = ON; both motor controllers use observer velocity"
                                  if observer_feedback else
                                  "Observer feedback = OFF; original encoder feedback retained")
                            print("Firmware checkpoint =", PATCH_VERSION)
                            print("Startup patch =", STARTUP_PATCH)
                            print("Quiet startup wait = 500 ms; motors disabled")
                            self.left_test_active.value = False
                            self.right_test_active.value = False
                            self.test_profile = None
                            self.capture_test_profile = False
                            gc.collect()
                            # Yield during the wait: sleeping here would block all tasks.
                            # Start the clock AFTER header output and collection.
                            self.arm_deadline = ticks_add(ticks_ms(), 500)
                            self.state = self.S13_ARM_TEST

                    elif char_in in {"l", "L"}:
                        self.test_profile = None
                        self.capture_test_profile = False
                        self.velocity_list = self.left_vel
                        self.time_list = self.left_time
                        self.position_list = self.left_pos
                        self.eff_list = self.left_eff
                        self.count = self.left_count
                        self.observed_list = self.left_observed
                        self.left_test_active.value = True
                        print("Left motor selected\n"
                            + "Setpoint = " + str(self.setpoint.value) + "rad/s\n"
                            + "Kp = " + str(self.kp.value) + "\n"
                            + "Ki = " + str(self.ki.value) + "\n"
                            + "Task Period = 10 ms \n"
                            + ("PI Control Structure \n" if self.ki.value > 0
                               else "Proportional Control Structure \n")
                            + "Duration = 2 seconds \n"
                            + "Battery Voltage Ref = 9v \n"
                            + "Voltage Limit: -9v to 9v \n"
                        )
                        self.state = self.S3_LEFT

                    elif char_in in {"r", "R"}:
                        self.test_profile = None
                        self.capture_test_profile = False
                        self.velocity_list = self.right_vel
                        self.time_list = self.right_time
                        self.position_list = self.right_pos
                        self.eff_list = self.right_eff
                        self.count = self.right_count
                        self.observed_list = self.right_observed
                        self.right_test_active.value = True
                        print("Right motor selected\n"
                            + "Setpoint = " + str(self.setpoint.value) + "rad/s\n"
                            + "Kp = " + str(self.kp.value) + "\n"
                            + "Ki = " + str(self.ki.value) + "\n"
                            + "Task Period = 10 ms \n"
                            + ("PI Control Structure \n" if self.ki.value > 0
                               else "Proportional Control Structure \n")
                            + "Duration = 2 seconds \n"
                            + "Battery Voltage Ref = 9v \n"
                            + "Voltage Limit: -9v to 9v \n"
                            )
                        self.state = self.S4_RIGHT

                    elif char_in in {"p", "P"}:
                        self.state = self.S8_PROPORTIONAL
                        print("Enter kp: ")

                    elif char_in in {"s", "S"}:
                        self.state = self.S9_SETPOINT
                        print("Enter velocity setpoint [rad/sec]: ")

                    elif char_in in {"e", "E"}:
                        self.state = self.S5_EXIT

                    elif char_in in {"o", "O"}:
                        if self.line_controller is None:
                            print("Line control disabled in Lab 0x09 motor-only mode")
                            print("Waiting For Input >>>")
                            yield self.state
                            continue
                        self.state = self.S10_LINE_MENU
                        self.line_menu_active.value = True
                        print(self.control_menu)
                        print("Waiting For Input >>>")

                    elif char_in not in {"\r", "\n"}:
                        print("Invalid input")

            elif self.state == self.S2_HELP:
                print(self.help_menu)
                self.state = self.S1_IDLE
                print("Waiting For Input >>>")

            elif self.state == self.S13_ARM_TEST:
                # Existing global x/e handlers can cancel this state.
                # Do not print or collect garbage as the motors are armed.
                if ticks_diff(ticks_ms(), self.arm_deadline) >= 0:
                    for scheduled_task in self.motor_scheduler_tasks:
                        scheduled_task.reset_profile()
                    self.capture_test_profile = True
                    self.left_test_active.value = True
                    self.right_test_active.value = True
                    self.state = self.S3_LEFT

            elif self.state == self.S3_LEFT:
                if not self.left_test_active.value and not self.right_test_active.value:
                    if self.capture_test_profile:
                        # Construct the table before status/CSV printing can block.
                        self.test_profile = cotask.task_list.profile()
                        self.capture_test_profile = False
                    self.print_observer_status()
                    print("duty_cycle_pct, time_s, position_rad, velocity_rad_s, observer_velocity_rad_s")
                    self.print_index = 0
                    self.state = self.S6_PRINT

            elif self.state == self.S4_RIGHT:
                if not self.right_test_active.value:
                    self.print_observer_status()
                    print("duty_cycle_pct, time_s, position_rad, velocity_rad_s, observer_velocity_rad_s")
                    self.print_index = 0
                    self.state = self.S6_PRINT

            elif self.state  == self.S5_EXIT:
                print("Exiting Program")
                raise KeyboardInterrupt

            elif self.state == self.S6_PRINT:
                if self.print_index < self.count.value:
                    print(str(self.eff_list.value[self.print_index]) + ', ' + str(self.time_list.value[self.print_index])
                                + ', ' + str(self.position_list.value[self.print_index])
                                + ', ' + str(self.velocity_list.value[self.print_index])
                                + ', ' + str(self.observed_list.value[self.print_index])
                        )
                    self.print_index += 1
                else:
                    self.count.value = 0
                    gc.collect()
                    print("End of data \n")
                    self.print_index = 0
                    self.state = self.S1_IDLE
                    print("Waiting For Input >>>")

            elif self.state in (self.S7_INTEGRAL, self.S8_PROPORTIONAL):
                if char_in is not None:

                    if char_in in digits and len(char_buf) < 24:
                        self.ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "-" and len(char_buf) == 0:
                        self.ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "." and "." not in char_buf:
                        self.ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "\x7f" and len(char_buf) > 0:
                        self.ser.write(char_in)
                        char_buf.pop()

                    elif char_in in term:
                        self.ser.write("\r\n")
                        if len(char_buf) == 0:
                            self.ser.write("\r\n")
                            self.ser.write("Value not changed\r\n")
                            char_buf = []
                            done = True

                        elif char_buf not in (["-"], ["."], ["-", "."]):
                            self.ser.write("\r\n")
                            value = float("".join(char_buf))
                            if not isfinite(value) or value < 0:
                                print("Gain must be finite and nonnegative")
                                char_buf = []
                                yield self.state
                                continue
                            if self.state == self.S7_INTEGRAL:
                                self.ki.value = value
                                self.ser.write(f"Ki_sample set to {value} \r\n")
                            elif self.line_menu_active.value:
                                self.kp_line.value = value
                                self.ser.write(f"kp for Line Sensing set to {value} \r\n")
                            else:
                                self.kp.value = value
                                self.ser.write(f"kp set to {value} \r\n")
                            char_buf = []
                            done = True
                    if done:
                        done = False
                        if self.line_menu_active.value:
                            self.state = self.S10_LINE_MENU
                        else:
                            self.state = self.S1_IDLE
                        print("Waiting For Input >>>")

            elif self.state == self.S9_SETPOINT:
                if char_in is not None:

                    if char_in in digits and len(char_buf) < 24:
                        self.ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "-" and len(char_buf) == 0:
                        self.ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "." and "." not in char_buf:
                        self.ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "\x7f" and len(char_buf) > 0:
                        self.ser.write(char_in)
                        char_buf.pop()

                    elif char_in in term:
                        self.ser.write("\r\n")
                        if len(char_buf) == 0:
                            self.ser.write("\r\n")
                            self.ser.write("Value not changed\r\n")
                            char_buf = []
                            done = True

                        elif char_buf not in (["-"], ["."], ["-", "."]):
                            self.ser.write("\r\n")
                            value = float("".join(char_buf))
                            if not isfinite(value):
                                print("Setpoint must be finite")
                                char_buf = []
                                yield self.state
                                continue
                            if self.line_menu_active.value:
                                if self.edit_speed_limit:
                                    if value <= 0:
                                        print("Speed limit must be positive")
                                        char_buf = []
                                        yield self.state
                                        continue
                                    self.line_controller.max_speed = value
                                    self.ser.write(f"Wheel-speed limit set to {value} \r\n")
                                else:
                                    self.base_speed.value = value
                                    self.ser.write(f"Base speed set to {value} \r\n")
                            else:
                                self.setpoint.value = value
                                self.ser.write(f"Setpoint set to {value} \r\n")
                            char_buf = []
                            done = True

                    if done:
                        done = False
                        self.edit_speed_limit = False
                        if self.line_menu_active.value:
                            self.state = self.S10_LINE_MENU
                        else:
                            self.state = self.S1_IDLE
                        print("Waiting For Input >>>")

            elif self.state == self.S10_LINE_MENU:
                if char_in is not None:
                    if char_in in {"h", "H", "o", "O"}:
                        print(self.control_menu)
                        print("Waiting For Input >>>")

                    elif char_in in {"p", "P"}:
                        self.state = self.S8_PROPORTIONAL
                        print("Enter kp for Line Sensing: ")

                    elif char_in in {"s", "S", "v", "V"}:
                        self.edit_speed_limit = char_in in {"v", "V"}
                        self.state = self.S9_SETPOINT
                        print("Enter verified maximum wheel speed [rad/s]: "
                              if self.edit_speed_limit else
                              "Enter base speed for Line Sensing [rad/s]: ")

                    elif char_in in {"f", "F", "c", "C"}:
                        line = self.line_controller
                        if (not isfinite(self.base_speed.value)
                                or not isfinite(self.kp_line.value)
                                or not isfinite(self.kp.value)
                                or not isfinite(self.ki.value) or self.ki.value < 0
                                or not 0 < self.base_speed.value < line.max_speed
                                or self.kp_line.value <= 0 or self.kp.value <= 0):
                            print("Set positive wheel/line gains and a base speed "
                                  "below the verified speed limit before starting.")
                            print("Waiting For Input >>>")
                        else:
                            self.left_test_active.value = False
                            self.right_test_active.value = False
                            self.left_setpoint_line.value = 0.0
                            self.right_setpoint_line.value = 0.0
                            line.collecting = char_in in {"c", "C"}
                            self.print_line_settings()
                            self.state = self.S11_LINE_FOLLOW
                            self.follow_active.value = True
                            print("Starting Line Follow mode")

                    elif char_in in {"e", "E"}:
                        self.follow_active.value = False
                        self.line_menu_active.value = False
                        self.state = self.S1_IDLE
                        print(self.help_menu)
                        print("Waiting For Input >>>")

            elif self.state == self.S11_LINE_FOLLOW:
                if not self.follow_active.value:
                    line = self.line_controller
                    if line.state != line.S2_FOLLOW:
                        print("Line stopped:", line.status)
                        if line.collecting:
                            print("time_s, centroid_mm")
                            self.print_index = 0
                            self.state = self.S12_LINE_PRINT
                        else:
                            self.state = self.S10_LINE_MENU
                            print("Waiting For Input >>>")

            elif self.state == self.S12_LINE_PRINT:
                line = self.line_controller
                if self.print_index < line.count:
                    i = self.print_index
                    print(str(line.times[i]) + ", " + str(line.centroids[i]))
                    self.print_index += 1
                else:
                    print("End of data")
                    self.state = self.S10_LINE_MENU
                    print("Waiting For Input >>>")

            else:
                raise ValueError('Invalid state')

            yield self.state

    def print_line_settings(self):
        line = self.line_controller
        print("Logging interval s =", line.log_interval)
        print("Base speed rad/s =", self.base_speed.value)
        print("Line Kp (rad/s)/mm =", self.kp_line.value)
        print("Wheel Kp =", self.kp.value)
        print("Wheel Ki =", self.ki.value)
        print("Task Period = 10 ms")
        print("Line period ms =", line.period_ms)
        print("Wheel-speed limit rad/s =", line.max_speed)
        print("Collection duration s =", line.duration)
        print("ADC = repeated read; 10 samples/channel; 13 channels")
        print("Emitters = both on")
        print("Battery Voltage Ref = 9v")
        print("Voltage Limit: -9v to 9v")
        print("x to stop; e to exit")

    def print_observer_status(self):
        for name, motor in zip(("LEFT", "RIGHT"), self.motor_tasks):
            if motor.dt_count:
                print("Observer intervals", name, "n=", motor.dt_count,
                      "min_s=", motor.dt_min, "mean_s=", motor.dt_sum / motor.dt_count,
                      "max_s=", motor.dt_max)
                print("Last current estimate", name, "rad/s=", motor.last_estimate)
