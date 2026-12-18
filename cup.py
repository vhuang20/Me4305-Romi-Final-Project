from math import isfinite, pi
from time import ticks_diff

class Cup:
    def __init__(self, controller):
        self.controller = controller
        # Starting values: measure and tune on your track.
        self.center_distance = 0.03     # m: sensor-to-turn-center offset
        self.push_distance = 0.31        # m: travel toward cup
        self.return_distance = 0.30      # m: travel back to intersection
        self.turn_to_cup_degrees = 52.0   # counterclockwise
        self.turn_back_degrees = 70.0     # clockwise
        self.center_speed = 2.0          # wheel rad/s
        self.push_speed = 6.0
        self.return_speed = 6.0
        self.turn_speed = 6.0
        self.reacquire_speed = 2.0
        # Encoder-based straightening during push/return; 0 disables it.
        # Wheel-speed feedback remains in the existing motor tasks.
        self.straight_gain = 8.0       # (wheel rad/s) per metre of wheel-path mismatch
        self.straight_max_trim = 0.6  # maximum wheel-speed correction, rad/s
        self.pause_ms = 600
        self.move_timeout_ms = 12000
        self.turn_timeout_ms = 8000
        self.reacquire_timeout_ms = 8000
        self.line_loss_ms = 1
        # CP3 corner: after the first confirmed post-cup line loss, roll forward
        # to put the axle closer to the corner and turn clockwise toward CP4.
        self.corner_center_distance = 0.0001  # m, tune on the physical track
        self.corner_center_speed = 1.0        # wheel rad/s
        self.corner_turn_degrees = 59.0
        self.corner_turn_speed = 5.0         # wheel rad/s
        self.corner_turn_direction = -1      # -1 clockwise; +1 counterclockwise
        self.corner_seek_speed = 1.0          # wheel rad/s
        self.corner_done = False
        self.loop = None
        self.distance = 0.0
        self.heading = 0.0
        self.previous_heading = 0.0
        self.started = 0
        self.last_update = 0
        self.loss_started = None
        self.wheel_difference = 0.0

    def _speed(self, requested):
        speed = min(requested, self.controller.max_speed)
        if not isfinite(speed) or speed <= 0:
            raise ValueError("Invalid cup speed")
        return speed

    def _start_move(self, phase, speed, now):
        c = self.controller
        self.distance = 0.0
        self.wheel_difference = 0.0
        self.started = now
        self.last_update = now
        c.phase = phase
        c.status = phase
        c.left_setpoint.value = speed
        c.right_setpoint.value = speed

    def _start_turn(self, phase, direction, now, speed_override=None):
        c = self.controller
        self.previous_heading = c._read_heading()
        self.heading = 0.0
        self.started = now
        c.phase = phase
        c.status = phase
        speed = self._speed(self.turn_speed if speed_override is None else speed_override)
        # These wheel signs match the tested garage turns.
        c.left_setpoint.value = direction * speed
        c.right_setpoint.value = -direction * speed

    def _pause(self, phase, now):
        c = self.controller
        c.left_setpoint.value = 0.0
        c.right_setpoint.value = 0.0
        c.phase = phase
        c.status = phase
        self.started = now

    def start(self, now):
        self.corner_done = False
        self.loop = None
        self._start_move("cup_center", self._speed(self.center_speed), now)

    def update(self, now):
        c = self.controller
        phase = c.phase
        if phase == "cup_loop":
            self.loop.update(now)
        elif phase in ("cup_center", "cup_push", "cup_return", "cup_corner_center"):
            dt = ticks_diff(now, self.last_update) / 1000
            self.last_update = now
            left, right = c.left_speed.value, c.right_speed.value
            if dt < 0 or not isfinite(left) or not isfinite(right):
                raise ValueError("Invalid cup odometry")
            direction = -1 if phase == "cup_return" else 1
            self.distance += direction * c.wheel_radius * (left + right) * 0.5 * dt
            if phase in ("cup_push", "cup_return"):
                self.wheel_difference += direction * c.wheel_radius * (left - right) * dt
                base = self._speed(self.push_speed if phase == "cup_push" else self.return_speed)
                limit = min(self.straight_max_trim, base, c.max_speed - base)
                trim = max(-limit, min(limit, self.straight_gain * self.wheel_difference))
                c.left_setpoint.value = direction * (base - trim)
                c.right_setpoint.value = direction * (base + trim)
            target = (self.return_distance if phase == "cup_return" else
                      self.center_distance if phase == "cup_center" else
                      self.corner_center_distance if phase == "cup_corner_center" else self.push_distance)
            if not isfinite(target) or target <= 0:
                raise ValueError("Invalid cup travel distance")
            if self.distance >= target:
                self._pause({"cup_center": "cup_wait_center", "cup_push": "cup_wait_push", "cup_return": "cup_wait_return", "cup_corner_center": "cup_wait_corner_center"}[phase], now)
            elif ticks_diff(now, self.started) >= self.move_timeout_ms:
                c.stop("Cup movement timeout: " + phase)
        elif phase in ("cup_turn_out", "cup_turn_back", "cup_corner_turn"):
            heading = c._read_heading()
            delta = (heading - self.previous_heading + pi) % (2 * pi) - pi
            self.heading += delta
            self.previous_heading = heading
            target = (self.turn_to_cup_degrees if phase == "cup_turn_out" else
                      self.corner_turn_degrees if phase == "cup_corner_turn" else self.turn_back_degrees)
            if not isfinite(target) or not 0 < target <= 180:
                raise ValueError("Invalid cup turn target")
            if abs(self.heading) >= target * pi / 180:
                self._pause("cup_wait_turn_out" if phase == "cup_turn_out" else
                            "cup_wait_corner_turn" if phase == "cup_corner_turn" else "cup_wait_turn_back", now)
            elif ticks_diff(now, self.started) >= self.turn_timeout_ms:
                c.stop("Cup turn timeout: " + phase)
        elif phase in ("cup_wait_center", "cup_wait_turn_out", "cup_wait_push", "cup_wait_return", "cup_wait_turn_back", "cup_wait_corner_center", "cup_wait_corner_turn"):
            if ticks_diff(now, self.started) < self.pause_ms:
                return
            if phase == "cup_wait_center":
                self._start_turn("cup_turn_out", 1, now)
            elif phase == "cup_wait_turn_out":
                self._start_move("cup_push", self._speed(self.push_speed), now)
            elif phase == "cup_wait_push":
                self._start_move("cup_return", -self._speed(self.return_speed), now)
            elif phase == "cup_wait_return":
                self._start_turn("cup_turn_back", -1, now)
            elif phase == "cup_wait_corner_center":
                if self.corner_turn_direction not in (-1, 1):
                    raise ValueError("Invalid corner turn direction")
                self._start_turn("cup_corner_turn", self.corner_turn_direction, now, self.corner_turn_speed)
            elif phase == "cup_wait_corner_turn":
                self._start_move("cup_seek_line", self._speed(self.corner_seek_speed), now)
            else:
                self._start_move("cup_seek_line", self._speed(self.reacquire_speed), now)
        elif phase in ("cup_seek_line", "cup_follow_line"):
            weights, white, black, line = c._read_track()
            good = (0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12)
            wide = sum(weights[i] >= 0.50 for i in good) >= 8
            if phase == "cup_seek_line":
                if line and not wide:
                    if self.corner_done:
                        from loop import Loop
                        self.loop = Loop(c)
                        self.loop.start(now)
                    else:
                        c.phase = "cup_follow_line"
                        c.status = "Following line after cup"
                        self.loss_started = None
                    c._line_from_weights(weights)
                elif ticks_diff(now, self.started) >= self.reacquire_timeout_ms:
                    c.stop("Line not reacquired after cup")
            elif wide:
                # Crossings/dots are not line loss. Keep the previous commands
                # until the array sees an ordinary line again.
                self.loss_started = None
            elif line:
                self.loss_started = None
                c._line_from_weights(weights)
            else:
                if self.loss_started is None:
                    self.loss_started = now
                elif ticks_diff(now, self.loss_started) >= self.line_loss_ms:
                    if not self.corner_done:
                        self.corner_done = True
                        print("CP3 corner: confirmed line loss; centering before turn")
                        self._start_move("cup_corner_center", self._speed(self.corner_center_speed), now)
                    else:
                        c.stop("Line lost after CP3 corner")
