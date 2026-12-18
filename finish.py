from math import isfinite, pi
from time import ticks_diff

class Finish:
    def __init__(self, controller):
        self.c = controller
        # Initial estimates only: tune using CP7 and CP8 positions on your track.
        self.min_follow_distance = 1.20  # m after CP5-line acquisition
        self.loss_confirm_ms = 50
        self.center_distance = 0.0      # m extra after line loss; 0 pauses immediately
        self.center_speed = 1.0       # wheel rad/s
        self.turn_degrees = 22.0      # clockwise from CP7 approach
        self.turn_speed = 4
        self.reverse_distance = 0.42  # m from the turn position toward CP8
        self.reverse_speed = 9
        self.reverse_straight_gain = 4.0
        self.reverse_max_trim = 0.6
        self.pause_ms = 300
        self.follow_timeout_ms = 120000
        self.move_timeout_ms = 15000
        self.turn_timeout_ms = 8000
        self.mode = 'follow'
        self.distance = 0.0
        self.wheel_difference = 0.0
        self.started = self.last_time = 0
        self.lost_since = None
        self.heading = self.previous_heading = 0.0

    def start(self, now):
        self.mode = 'follow'
        self.distance = 0.0
        self.started = self.last_time = now
        self.lost_since = None
        self.c.status = 'Following line toward CP7'
        print('Finish: tracking from CP5 line')

    def update(self, now):
        c = self.c
        dt = ticks_diff(now, self.last_time) / 1000
        self.last_time = now
        left, right = c.left_speed.value, c.right_speed.value
        if dt < 0 or not isfinite(left) or not isfinite(right):
            raise ValueError('Invalid finish odometry')
        if self.mode in ('follow', 'center', 'reverse'):
            direction = -1 if self.mode == 'reverse' else 1
            self.distance += direction * c.wheel_radius * (left + right) * 0.5 * dt
        if self.mode == 'follow':
            if ticks_diff(now, self.started) >= self.follow_timeout_ms:
                c.stop('CP7 approach timeout')
                return
            weights, white, black, line = c._read_track()
            good = (0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12)
            wide = sum(weights[i] >= 0.50 for i in good) >= 8
            if wide:
                self.lost_since = None
            elif line:
                self.lost_since = None
                c._line_from_weights(weights)
            elif self.lost_since is None:
                self.lost_since = now
            elif ticks_diff(now, self.lost_since) >= self.loss_confirm_ms:
                if self.distance < self.min_follow_distance:
                    c.stop('Line lost before CP7 distance gate')
                    return
                print('Finish: line end; centering for CP7')
                self.distance = 0.0
                self.started = now
                if self.center_distance <= 0:
                    self.mode = 'wait_center'
                    c.left_setpoint.value = c.right_setpoint.value = 0.0
                else:
                    self.mode = 'center'
                    speed = min(self.center_speed, c.max_speed)
                    c.left_setpoint.value = c.right_setpoint.value = speed
        elif self.mode == 'center':
            if self.distance >= self.center_distance:
                c.left_setpoint.value = c.right_setpoint.value = 0.0
                self.mode = 'wait_center'
                self.started = now
            elif ticks_diff(now, self.started) >= self.move_timeout_ms:
                c.stop('CP7 centering timeout')
        elif self.mode == 'wait_center':
            if ticks_diff(now, self.started) >= self.pause_ms:
                self.previous_heading = c._read_heading()
                self.heading = 0.0
                self.mode = 'turn'
                self.started = now
                speed = min(self.turn_speed, c.max_speed)
                c.left_setpoint.value = -speed
                c.right_setpoint.value = speed
        elif self.mode == 'turn':
            heading = c._read_heading()
            self.heading += (heading - self.previous_heading + pi) % (2*pi) - pi
            self.previous_heading = heading
            if abs(self.heading) >= self.turn_degrees * pi / 180:
                c.left_setpoint.value = c.right_setpoint.value = 0.0
                self.mode = 'wait_turn'
                self.started = now
            elif ticks_diff(now, self.started) >= self.turn_timeout_ms:
                c.stop('CP7 turn timeout')
        elif self.mode == 'wait_turn':
            if ticks_diff(now, self.started) >= self.pause_ms:
                self.mode = 'reverse'
                self.distance = self.wheel_difference = 0.0
                self.started = now
                speed = min(self.reverse_speed, c.max_speed)
                c.left_setpoint.value = c.right_setpoint.value = -speed
        elif self.mode == 'reverse':
            if self.distance >= self.reverse_distance:
                c.stop('Reverse finish complete')
                return
            if ticks_diff(now, self.started) >= self.move_timeout_ms:
                c.stop('Reverse finish timeout')
                return
            self.wheel_difference -= c.wheel_radius * (left - right) * dt
            speed = min(self.reverse_speed, c.max_speed)
            limit = min(self.reverse_max_trim, speed, c.max_speed - speed)
            trim = max(-limit, min(limit, self.reverse_straight_gain * self.wheel_difference))
            c.left_setpoint.value = -(speed - trim)
            c.right_setpoint.value = -(speed + trim)
