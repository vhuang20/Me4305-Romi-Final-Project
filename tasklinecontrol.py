from array import array
from math import isfinite, pi
from time import ticks_ms, ticks_diff

# Line-following base wheel speeds (rad/s); None uses the PC/menu base speed.
LOOP_LINE_SPEED = 3.0      # After CP3 line reacquisition, through the loop
AFTER_LOOP_LINE_SPEED = 3.0 # After CP5 line reacquisition, toward CP7

class TaskLine:
    S0_INIT = 0
    S1_WAIT = 1
    S2_FOLLOW = 2

    def __init__(self, sensor,kp,
                 left_setpoint, right_setpoint, centroid, duration, follow_active,base_speed,period_ms=20, max_duration=65,
                 imu=None, yaw_test=False, kp_yaw=2.0,
                 yaw_request=0.25, yaw_duration=3.0,
                 target_heading=None, departure_test=False,
                 left_speed=None, right_speed=None, wheel_radius=0.035,
                 lane_spacing=0.200, lane_direction=1, departure_delay=2.0,
                 departure_timeout=10.0, max_heading=0.6,
                 lane_change=False, turnback_timeout=8.0,
                 white_threshold=0.15, line_threshold=0.5,
                 black_thresholds=None, clear_time=0.15, capture_time=0.06):
        if lane_change:
            departure_test = True
        self.lane_change = lane_change
        self.phase = "follow"
        self.turnback_timeout = turnback_timeout
        self.garage = None
        if lane_change:
            from garage import Garage
            self.garage = Garage(self)
        self.white_threshold = white_threshold
        self.line_threshold = line_threshold
        self.black_thresholds = list(black_thresholds) if black_thresholds is not None else [0.7] * 13
        self.clear_time = clear_time
        self.capture_time = capture_time
        self.white_since = None
        self.capture_since = None
        self.garage_white_since = None
        self.garage_white_confirm = 0.15  # seconds
        self.original_cleared = False
        self.turnback_started = 0
        if lane_change:
            if (len(self.black_thresholds) != 13
                    or not all(isfinite(v) for v in (white_threshold, line_threshold,
                        clear_time, capture_time, turnback_timeout))
                    or not all(isfinite(v) for v in self.black_thresholds)
                    or not 0 <= white_threshold < line_threshold
                    or not all(line_threshold < v <= 1 for v in self.black_thresholds)
                    or clear_time <= 0 or capture_time < 0 or turnback_timeout <= 0):
                raise ValueError("Invalid line-detection settings")
        self.sensor = sensor
        self.kp = kp
        self.left_setpoint = left_setpoint
        self.right_setpoint = right_setpoint
        self.centroid = centroid
        self.duration = duration
        self.base_speed = base_speed
        self.period_ms = period_ms
        self.max_duration = max_duration
        import gc

        self.log_interval = 0.5  # Save line-log samples every 500 ms.
        capacity = 0 if (yaw_test or departure_test) else int(max_duration / self.log_interval) + 20

        gc.collect()
        self.times = array('f', (0.0 for _ in range(capacity)))
        gc.collect()
        self.centroids = array('f', (0.0 for _ in range(capacity)))
        gc.collect()
        
        self.count = 0
        self.state = self.S0_INIT
        self.status = "Idle"
        self.started = 0
        self.collecting = False
        self.follow_active = follow_active
        self.max_speed = 0.0

        self.imu = imu
        self.yaw_test = yaw_test
        self.kp_yaw = kp_yaw
        self.yaw_request = yaw_request
        self.yaw_duration = yaw_duration
        self.yaw_rate = 0.0

        self.target_heading = target_heading
        self.relative_heading = 0.0
        self.previous_heading = 0.0
        self.departure_test = departure_test
        self.left_speed = left_speed
        self.right_speed = right_speed
        self.wheel_radius = wheel_radius
        self.lane_spacing = lane_spacing
        self.lane_direction = lane_direction
        self.departure_delay = departure_delay
        self.departure_timeout = departure_timeout
        self.max_heading = max_heading
        self.departing = False
        self.y_hat = 0.0
        self.forward_speed = 0.0
        self.departure_started = 0
        self.last_update = 0
        if departure_test:
            if (yaw_test or imu is None or left_speed is None or right_speed is None
                    or lane_direction not in (-1, 1)
                    or not all(isfinite(v) for v in (wheel_radius, lane_spacing,
                        departure_delay, departure_timeout, max_heading, yaw_request, kp_yaw))
                    or wheel_radius <= 0 or lane_spacing <= 0
                    or departure_delay < 0 or departure_timeout <= 0
                    or not 0 < max_heading < pi / 2
                    or yaw_request == 0 or kp_yaw <= 0):
                raise ValueError("Invalid departure settings")

    def _read_heading(self):
        heading = -self.imu.euler()[0] * pi / 180
        if not isfinite(heading):
            raise ValueError("Invalid heading")
        return heading

    def _start_departure(self):
        self.previous_heading = self._read_heading()
        self.relative_heading = 0.0
        self.y_hat = 0.0
        self.forward_speed = 0.0
        self.departure_started = ticks_ms()
        self.last_update = self.departure_started
        self.departing = True
        self.centroid.value = None
        self.status = "Departing"
        self.phase = "depart"
        self._departure_update()

    def _departure_update(self):
        now = ticks_ms()
        dt = ticks_diff(now, self.last_update) / 1000
        heading = self._read_heading()
        left = self.left_speed.value
        right = self.right_speed.value
        if dt < 0 or not all(isfinite(v) for v in (left, right)):
            raise ValueError("Invalid odometry")
        delta = (heading - self.previous_heading + pi) % (2 * pi) - pi
        self.relative_heading += delta
        self.previous_heading = heading
        self.last_update = now
        self.forward_speed = self.wheel_radius * (left + right) / 2

        self.y_hat += self.forward_speed * self.relative_heading * dt

        if self.lane_change:
            weights, white, black, line = self._read_track()
            if black:
                self.stop("All-black detected during maneuver")
                return
            if not self.original_cleared:
                if white:
                    if self.white_since is None:
                        self.white_since = now
                    elif ticks_diff(now, self.white_since) / 1000 >= self.clear_time:
                        self.original_cleared = True
                else:
                    self.white_since = None

        if abs(self.relative_heading) >= self.max_heading:
            self.stop("Departure heading limit")
            return
        if self.phase == "turn_back":
            if ticks_diff(now, self.turnback_started) / 1000 >= self.turnback_timeout:
                self.stop("Target-line timeout")
                return
            if self.original_cleared and line:
                if self.capture_since is None:
                    self.capture_since = now
                if ticks_diff(now, self.capture_since) / 1000 >= self.capture_time:
                    self.departing = False
                    self.phase = "follow_new"
                    self.status = "Following new line"
                    self._line_from_weights(weights)
                    return
            else:
                self.capture_since = None
        elif self.lane_direction * self.y_hat >= self.lane_spacing / 2:
            if not self.lane_change:
                self.stop("Step 5 halfway reached")
                return
            self.phase = "turn_back"
            self.status = "Turning back"
            self.turnback_started = now
        elif ticks_diff(now, self.departure_started) / 1000 >= self.departure_timeout:
            self.stop("Departure timeout")
            return

        self.yaw_rate = self.imu.angular_velocity()[2] * pi / 180
        base = self.base_speed.value
        if (not all(isfinite(v) for v in (base, self.max_speed, self.yaw_rate))
                or not 0 < base < self.max_speed):
            raise ValueError("Invalid departure control")
        request = self.lane_direction * abs(self.yaw_request)
        if self.phase == "turn_back":
            request = -request
        correction = self.kp_yaw * (request - self.yaw_rate)
        limit = min(base, self.max_speed - base)
        correction = max(-limit, min(limit, correction))
        self.left_setpoint.value = base + correction
        self.right_setpoint.value = base - correction

    def _read_track(self):
        weights = self.sensor.read_normalized()

        if len(weights) != 13:
            raise ValueError("Invalid line readings")

        # Channel 6 is index 5. Other channel positions unchanged
        good = (0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12)

        if not all(isfinite(weights[i]) and 0 <= weights[i] <= 1
                   for i in good):
            raise ValueError("Invalid line readings")

        white = all(weights[i] <= self.white_threshold for i in good)
        black = all(weights[i] >= self.black_thresholds[i] for i in good)
        active = sum(weights[i] >= self.line_threshold for i in good)
        line = not black and 0 < active < len(good)

        # Exclude the faulty channel from the centroid too.
        weights[5] = 0.0

        return weights, white, black, line

    def _line_from_weights(self, weights):
        total = sum(weights)
        if total <= 0:
            raise ValueError("Undefined centroid")
        position = sum((-24 + 4 * i) * weights[i] for i in range(13)) / total
        self.centroid.value = position
        base = self.base_speed.value
        if self.phase == "cup_loop" and self.garage is not None:
            loop = self.garage.cup.loop
            if loop is not None:
                chosen = AFTER_LOOP_LINE_SPEED if loop.mode == "finish" else LOOP_LINE_SPEED
                if chosen is not None:
                    base = chosen
        if (not all(isfinite(v) for v in (base, self.max_speed, self.kp.value))
                or not 0 < base < self.max_speed or self.kp.value < 0):
            raise ValueError("Invalid line settings")
        correction = self.kp.value * position
        limit = min(base, self.max_speed - base)
        correction = max(-limit, min(limit, correction))
        self.left_setpoint.value = base - correction
        self.right_setpoint.value = base + correction

    def _lane_follow(self, elapsed):
        weights, white, black, line = self._read_track()
        # Channel 6 is excluded, as in _read_track. Use line_threshold
        # because real white readings can exceed white_threshold.
        good = (0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12)
        no_line = all(weights[i] < self.line_threshold for i in good)

        if self.phase == "follow_new" and no_line:
            now = ticks_ms()
            if self.garage_white_since is None:
                self.garage_white_since = now
            elif ticks_diff(now, self.garage_white_since) / 1000 >= self.garage_white_confirm:
                self.garage_white_since = None
                self.garage.start()
            # Keep the previous wheel requests while confirming white.
            return

        self.garage_white_since = None
        if black:
            self.stop("Stop bar detected" if self.phase == "follow_new" else "All-black before departure")
        elif not line:
            self.stop("Line lost; readings=" + str(weights))
        else:
            self._line_from_weights(weights)
            if self.phase == "follow" and elapsed >= self.departure_delay:
                self._start_departure()

    def stop(self, reason="User stop"):
        if self.departing:
            reason += "; y={:.3f} m, heading={:.1f} deg, v={:.3f} m/s".format(
                self.y_hat, self.relative_heading * 180 / pi, self.forward_speed)
        self.departing = False
        self.follow_active.value = False
        self.left_setpoint.value = 0.0
        self.right_setpoint.value = 0.0
        self.centroid.value = None
        self.state = self.S0_INIT

        self.status = reason

    def run(self):
        while True:
            if self.state == self.S0_INIT:
                self.state = self.S1_WAIT

            elif self.state == self.S1_WAIT:
                if self.follow_active.value:
                    self.departing = False
                    self.phase = "follow"
                    self.garage_white_since = None
                    self.original_cleared = False
                    self.white_since = None
                    self.capture_since = None
                    if self.departure_test:
                        self.collecting = False
                    if self.yaw_test:
                        self.collecting = False
                        if self.target_heading is not None:
                            if (not isfinite(self.target_heading)
                                    or not isfinite(self.yaw_request)
                                    or self.target_heading * self.yaw_request <= 0):
                                self.stop("Heading target and yaw request must have the same nonzero sign")
                                yield self.state
                                continue
                            try:
                                self.previous_heading = self._read_heading()
                            except Exception:
                                self.stop("IMU heading read failed")
                                yield self.state
                                continue
                            self.relative_heading = 0.0
                    self.started = ticks_ms()
                    self.count = 0
                    self.status = "Following"
                    self.state = self.S2_FOLLOW

            elif self.state == self.S2_FOLLOW:
                elapsed = ticks_diff(ticks_ms(), self.started) / 1000

                if not self.follow_active.value:
                    self.stop()

                elif self.lane_change:
                    try:
                        if self.phase.startswith("garage_") or self.phase.startswith("cup_"):
                            self.garage.update()
                        elif self.departing:
                            self._departure_update()
                        else:
                            self._lane_follow(elapsed)
                    except Exception:
                        self.stop("Lane-change sensor/control error")

                elif self.departure_test and (self.departing or elapsed >= self.departure_delay):
                    try:
                        if not self.departing:
                            self._start_departure()
                        else:
                            self._departure_update()
                    except Exception:
                        self.stop("Departure sensor/control error")

                elif self.yaw_test:
                    if self.target_heading is not None:
                        try:
                            heading = self._read_heading()
                        except Exception:
                            self.stop("IMU heading read failed")
                            yield self.state
                            continue
                        # Accumulate short signed changes across 0/360 degrees.
                        delta = (heading - self.previous_heading + pi) % (2 * pi) - pi
                        self.relative_heading += delta
                        self.previous_heading = heading
                        direction = 1 if self.target_heading > 0 else -1
                        if direction * self.relative_heading >= abs(self.target_heading):
                            self.stop("Heading target reached: {:.1f} deg".format(
                                self.relative_heading * 180 / pi))
                            yield self.state
                            continue
                        if elapsed >= self.yaw_duration:
                            self.stop("Heading timeout: {:.1f} deg".format(
                                self.relative_heading * 180 / pi))
                            yield self.state
                            continue
                    if elapsed >= self.yaw_duration:
                        self.stop(
                            "Yaw test complete; final yaw rate = "
                            "{:.3f} rad/s".format(self.yaw_rate)
                        )

                    else:
                        # Hand test verified gyro Z, sign +1.
                        # Existing driver returns degrees/s; convert to rad/s.
                        self.yaw_rate = (
                            self.imu.angular_velocity()[2] * pi / 180
                        )
                        base = self.base_speed.value

                        if (not all(isfinite(v) for v in (
                                base, self.max_speed, self.kp_yaw,
                                self.yaw_request, self.yaw_rate,
                                self.yaw_duration))
                                or not 0 < base < self.max_speed
                                or self.kp_yaw <= 0
                                or self.yaw_duration <= 0):
                            self.stop("Invalid yaw-test settings")

                        else:
                            error = self.yaw_request - self.yaw_rate
                            correction = self.kp_yaw * error
                            limit = min(base, self.max_speed - base)
                            correction = max(-limit, min(limit, correction))
                            self.left_setpoint.value = base + correction
                            self.right_setpoint.value = base - correction

                elif self.collecting and elapsed >= self.duration:
                    self.stop("Run complete")

                else:
                    position = self.sensor.read_centroid()
                    self.centroid.value = position

                    if self.collecting and (
                        self.count == 0
                        or position is None
                        or elapsed - self.times[self.count - 1] >= self.log_interval
                    ):
                        if self.count >= len(self.times):
                            self.stop("Data buffer full")
                            yield self.state
                            continue
                        self.times[self.count] = elapsed
                        self.centroids[self.count] = (
                            float('nan') if position is None else position
                        )
                        self.count += 1

                    if position is None:
                        self.stop("Undefined centroid")

                    else:
                        base = self.base_speed.value
                        if (not all(isfinite(v) for v in
                                    (base, self.kp.value, self.max_speed))
                                or not 0 < base < self.max_speed
                                or self.kp.value < 0):
                            self.stop("Invalid line settings")
                            yield self.state
                            continue
                        correction = self.kp.value * position
                        # Keep forward wheel requests within the tested range.
                        limit = min(base, self.max_speed - base)
                        correction = max(-limit, min(limit, correction))

                        self.left_setpoint.value = base - correction
                        self.right_setpoint.value = base + correction

            yield self.state
