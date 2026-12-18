from math import isfinite, pi
from time import ticks_ms, ticks_diff

PLUS_APPROACH_SPEED_SCALE = 0.4  # Fraction of line-following wheel commands
# Zero-based sensor indices. Index 5 is the excluded faulty channel.
PLUS_CHECK_SENSORS = (2, 3, 4, 6, 7, 8, 9, 10)
PLUS_LEFT_SIDE_SENSORS = (2, 3)   # to the left of the ordinary center line
PLUS_RIGHT_SIDE_SENSORS = (9, 10) # to the right of the ordinary center line
PLUS_MIN_SENSOR_COUNT = 4        # qualifying sensors in the checked region

class Garage:
    def __init__(self, controller):
        self.controller = controller
        import gc
        gc.collect()
        from cup import Cup
        self.cup = Cup(controller)
        from pyb import Pin
        self.bumpers = (
            Pin(Pin.cpu.C8, Pin.IN, Pin.PULL_UP),
            Pin(Pin.cpu.C9, Pin.IN, Pin.PULL_UP),
            Pin(Pin.cpu.C10, Pin.IN, Pin.PULL_UP),
            Pin(Pin.cpu.C11, Pin.IN, Pin.PULL_UP),
            Pin(Pin.cpu.C12, Pin.IN, Pin.PULL_UP),
            Pin(Pin.cpu.D2, Pin.IN, Pin.PULL_UP),
        )
        self.garage_entry_distance = 0.045  # metres; tune on the track
        self.garage_entry_speed = 4.0  # wheel rad/s
        self.garage_entry_timeout = 8.0  # seconds
        self.entry_distance = 0.0
        self.entry_last_update = 0
        self.backup_distance = 0.02  # m, adjust after testing
        self.backup_speed = 4.0  # wheel rad/s
        self.backup_timeout = 3.0
        self.exit_turn_degrees = 68.0
        self.exit_speed = 1.0
        self.exit_seek_timeout = 8.0
        self.exit_follow_timeout = 20.0
        # A crossing should cover several sensors on BOTH sides of the bar.
        # These starter settings can be tuned using actual sensor readings.
        self.intersection_threshold = 0.15
        self.intersection_channels = PLUS_MIN_SENSOR_COUNT
        self.intersection_side_channels = 1
        self.intersection_confirm_ms = 0  # 0 accepts one sample; raise if false triggers occur
        self.exit_mark_since = None
        self.exit_lost_since = None
        self.garage_turn_speed = 5.0
        self.garage_turn_degrees = 37.0  # current tested setting
        self.garage_drive_speed = 6.0
        # Wheel-distance correction for the wall approach only; set gain to 0 to disable.
        self.garage_straight_gain = 8.0
        self.garage_straight_max_trim = 0.8  # wheel rad/s
        self.garage_wheel_difference = 0.0
        self.garage_drive_last_update = 0
        self.garage_turn_timeout = 8.0
        self.garage_drive_timeout = 10.0
        self.garage_settle_time = 0.6
        self.garage_heading = 0.0
        self.garage_previous_heading = 0.0
        self.garage_started = 0

    def _bumper_pressed(self):
        return any(pin.value() == 0 for pin in self.bumpers)

    def start(self):
        controller = self.controller
        if self._bumper_pressed():
            controller.stop("Bumper pressed before garage entry")
            return
        speed = min(self.garage_entry_speed, controller.max_speed)
        if not isfinite(speed) or speed <= 0:
            raise ValueError("Invalid garage entry speed")
        self.entry_distance = 0.0
        self.garage_started = ticks_ms()
        self.entry_last_update = self.garage_started
        controller.phase = "garage_forward"
        controller.status = "Garage: driving forward into garage"
        controller.left_setpoint.value = speed
        controller.right_setpoint.value = speed

    def _start_turn(self, now):
        controller = self.controller
        self.garage_previous_heading = controller._read_heading()
        self.garage_heading = 0.0
        self.garage_started = now
        controller.phase = "garage_turn"
        controller.status = "Garage: turning clockwise"
        speed = min(self.garage_turn_speed, controller.max_speed)
        if not isfinite(speed) or speed <= 0:
            raise ValueError("Invalid garage turn speed")
        # Reverse the previous turn direction based on the robot test.
        controller.left_setpoint.value = -speed
        controller.right_setpoint.value = speed

    def update(self):
        controller = self.controller
        now = ticks_ms()
        if controller.phase.startswith("cup_"):
            self.cup.update(now)
            return
        if controller.phase in ("garage_forward", "garage_entry_settle", "garage_turn", "garage_settle") and self._bumper_pressed():
            controller.stop("Bumper pressed before wall approach")
            return
        if controller.phase in ("garage_exit_turn", "garage_exit_settle", "garage_seek_line", "garage_exit_follow") and self._bumper_pressed():
            controller.stop("Unexpected bumper contact during garage exit")
            return
        if controller.phase == "garage_drive" and self._bumper_pressed():
            self.entry_distance = 0.0
            self.entry_last_update = now
            self.garage_started = now
            controller.phase = "garage_backup"
            controller.status = "Garage: backing away from wall"
            speed = min(self.backup_speed, controller.max_speed)
            if not isfinite(speed) or speed <= 0:
                raise ValueError("Invalid backup speed")
            controller.left_setpoint.value = -speed
            controller.right_setpoint.value = -speed
            return
        if controller.phase == "garage_forward":
            dt = ticks_diff(now, self.entry_last_update) / 1000
            self.entry_last_update = now
            left = controller.left_speed.value
            right = controller.right_speed.value
            if dt < 0 or not isfinite(left) or not isfinite(right):
                raise ValueError("Invalid garage entry odometry")
            self.entry_distance += controller.wheel_radius * (left + right) * 0.5 * dt
            if self.entry_distance >= self.garage_entry_distance:
                controller.left_setpoint.value = 0.0
                controller.right_setpoint.value = 0.0
                self.garage_started = now
                controller.phase = "garage_entry_settle"
                controller.status = "Garage: entry complete"
            elif ticks_diff(now, self.garage_started) / 1000 >= self.garage_entry_timeout:
                controller.stop("Garage entry timeout; distance={:.3f} m".format(self.entry_distance))
        elif controller.phase == "garage_entry_settle":
            if ticks_diff(now, self.garage_started) / 1000 >= self.garage_settle_time:
                self._start_turn(now)
        elif controller.phase == "garage_turn":
            heading = controller._read_heading()
            delta = (heading - self.garage_previous_heading + pi) % (2 * pi) - pi
            self.garage_heading += delta
            self.garage_previous_heading = heading
            if abs(self.garage_heading) >= self.garage_turn_degrees * pi / 180:
                controller.left_setpoint.value = 0.0
                controller.right_setpoint.value = 0.0
                self.garage_started = now
                controller.phase = "garage_settle"
                controller.status = "Garage: turn complete"
            elif ticks_diff(now, self.garage_started) / 1000 >= self.garage_turn_timeout:
                controller.stop("Garage turn timeout; heading={:.1f} deg".format(
                    self.garage_heading * 180 / pi))
        elif controller.phase == "garage_settle":
            if ticks_diff(now, self.garage_started) / 1000 >= self.garage_settle_time:
                speed = min(self.garage_drive_speed, controller.max_speed)
                if not isfinite(speed) or speed <= 0:
                    raise ValueError("Invalid garage drive speed")
                controller.left_setpoint.value = speed
                controller.right_setpoint.value = speed
                self.garage_started = now
                self.garage_drive_last_update = now
                self.garage_wheel_difference = 0.0
                controller.phase = "garage_drive"
                controller.status = "Garage: driving toward wall"
        elif controller.phase == "garage_drive":
            dt = ticks_diff(now, self.garage_drive_last_update) / 1000
            self.garage_drive_last_update = now
            left = controller.left_speed.value
            right = controller.right_speed.value
            if dt < 0 or not isfinite(left) or not isfinite(right):
                raise ValueError("Invalid garage wall approach odometry")
            self.garage_wheel_difference += controller.wheel_radius * (left - right) * dt
            speed = min(self.garage_drive_speed, controller.max_speed)
            limit = min(self.garage_straight_max_trim, speed, controller.max_speed - speed)
            trim = max(-limit, min(limit, self.garage_straight_gain * self.garage_wheel_difference))
            controller.left_setpoint.value = speed - trim
            controller.right_setpoint.value = speed + trim
            if ticks_diff(now, self.garage_started) / 1000 >= self.garage_drive_timeout:
                controller.stop("Garage wall approach timeout")

        elif controller.phase == "garage_backup":
            dt = ticks_diff(now, self.entry_last_update) / 1000
            self.entry_last_update = now
            left = controller.left_speed.value
            right = controller.right_speed.value
            if dt < 0 or not isfinite(left) or not isfinite(right):
                raise ValueError("Invalid backup odometry")
            self.entry_distance -= controller.wheel_radius * (left + right) * 0.5 * dt
            if self.entry_distance >= self.backup_distance:
                controller.left_setpoint.value = 0.0
                controller.right_setpoint.value = 0.0
                self.garage_started = now
                controller.phase = "garage_backup_settle"
            elif ticks_diff(now, self.garage_started) / 1000 >= self.backup_timeout:
                controller.stop("Garage backup timeout")
        elif controller.phase == "garage_backup_settle":
            if ticks_diff(now, self.garage_started) / 1000 >= self.garage_settle_time:
                if self._bumper_pressed():
                    controller.stop("Bumper still pressed after backup")
                    return
                self.garage_previous_heading = controller._read_heading()
                self.garage_heading = 0.0
                self.garage_started = now
                speed = min(self.garage_turn_speed, controller.max_speed)
                controller.left_setpoint.value = speed
                controller.right_setpoint.value = -speed
                controller.phase = "garage_exit_turn"
                controller.status = "Garage: turning counterclockwise"
        elif controller.phase == "garage_exit_turn":
            heading = controller._read_heading()
            delta = (heading - self.garage_previous_heading + pi) % (2 * pi) - pi
            self.garage_heading += delta
            self.garage_previous_heading = heading
            if abs(self.garage_heading) >= self.exit_turn_degrees * pi / 180:
                controller.left_setpoint.value = 0.0
                controller.right_setpoint.value = 0.0
                self.garage_started = now
                controller.phase = "garage_exit_settle"
            elif ticks_diff(now, self.garage_started) / 1000 >= self.garage_turn_timeout:
                controller.stop("Garage exit turn timeout")
        elif controller.phase == "garage_exit_settle":
            if ticks_diff(now, self.garage_started) / 1000 >= self.garage_settle_time:
                speed = min(self.exit_speed, controller.max_speed)
                if not isfinite(speed) or speed <= 0:
                    raise ValueError("Invalid exit speed")
                controller.left_setpoint.value = speed
                controller.right_setpoint.value = speed
                self.garage_started = now
                self.exit_mark_since = None
                controller.phase = "garage_seek_line"
                controller.status = "Garage: seeking exit line"
        elif controller.phase in ("garage_seek_line", "garage_exit_follow"):
            weights, white, black, line = controller._read_track()
            threshold = self.intersection_threshold
            left_hits = sum(weights[i] >= threshold for i in PLUS_LEFT_SIDE_SENSORS)
            right_hits = sum(weights[i] >= threshold for i in PLUS_RIGHT_SIDE_SENSORS)
            total_hits = sum(weights[i] >= threshold for i in PLUS_CHECK_SENSORS)
            wide = (total_hits >= self.intersection_channels
                    and left_hits >= self.intersection_side_channels
                    and right_hits >= self.intersection_side_channels)
            # Check in BOTH exit states: the crossing may be the first line seen.
            if wide:
                if self.exit_mark_since is None:
                    self.exit_mark_since = now
                if ticks_diff(now, self.exit_mark_since) >= self.intersection_confirm_ms:
                    print("Intersection detected: readings=", weights)
                    self.cup.start(now)
                    return
            else:
                self.exit_mark_since = None
            if controller.phase == "garage_seek_line":
                if line and not wide:
                    controller.phase = "garage_exit_follow"
                    controller.status = "Garage: following exit line"
                    self.garage_started = now
                    self.exit_lost_since = None
                    controller._line_from_weights(weights)
                elif ticks_diff(now, self.garage_started) / 1000 >= self.exit_seek_timeout:
                    controller.stop("Garage exit line not found")
            else:
                if not wide:
                    if line:
                        self.exit_lost_since = None
                        controller._line_from_weights(weights)
                        controller.left_setpoint.value *= PLUS_APPROACH_SPEED_SCALE
                        controller.right_setpoint.value *= PLUS_APPROACH_SPEED_SCALE
                    else:
                        if self.exit_lost_since is None:
                            self.exit_lost_since = now
                        elif ticks_diff(now, self.exit_lost_since) >= 250:
                            controller.stop("Garage exit line lost")
                if controller.follow_active.value and ticks_diff(now, self.garage_started) / 1000 >= self.exit_follow_timeout:
                    controller.stop("Garage exit intersection timeout")
