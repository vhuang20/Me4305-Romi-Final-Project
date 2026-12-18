from math import isfinite, pi
from time import ticks_diff

# Adjustable junction filtering; 0 degrees disables it for comparison.
JUNCTION_FILTER_LEAD_DEGREES = 20.0
JUNCTION_SENSOR_WINDOW_MM = 10.0  # radius around last trusted line centroid

class Loop:
    def __init__(self, controller):
        self.c = controller
        # Start tracking just after CP3 line reacquisition, before reaching CP4A.
        self.exit_angle_degrees = 325.0
        self.min_distance = 1.10       # m since tracking started; prevents early exit
        self.follow_timeout_ms = 120000
        self.exit_speed = 5          # wheel rad/s; straight departure original is 1.5
        self.blind_distance = 0.22    # m, from exit trigger before searching for CP5 line
        self.max_exit_distance = 0.45 # m, total departure distance before stopping
        self.exit_timeout_ms = 15000
        self.line_loss_ms = 250
        self.last_time = 0
        self.last_heading = 0.0
        self.heading = 0.0
        self.distance = 0.0
        self.started = 0
        self.loss_started = None
        self.mode = 'follow'
        self.finish = None
        self.last_loop_centroid = None
        self.junction_filter_active = False

    def start(self, now):
        self.last_heading = self.c._read_heading()
        self.last_time = self.started = now
        self.heading = self.distance = 0.0
        self.loss_started = None
        self.mode = 'follow'
        self.last_loop_centroid = None
        self.junction_filter_active = False
        self.c.phase = 'cup_loop'
        self.c.status = 'Following loop'
        print('Loop tracking started')

    def update(self, now):
        c = self.c
        if self.mode == 'finish':
            self.finish.update(now)
            return
        dt = ticks_diff(now, self.last_time) / 1000
        self.last_time = now
        left, right = c.left_speed.value, c.right_speed.value
        if dt < 0 or not isfinite(left) or not isfinite(right):
            raise ValueError('Invalid loop odometry')
        # Only count forward distance so small reversals cannot satisfy the gate.
        self.distance += max(0.0, c.wheel_radius * (left + right) * 0.5 * dt)
        if self.mode == 'follow':
            heading = c._read_heading()
            self.heading += (heading - self.last_heading + pi) % (2 * pi) - pi
            self.last_heading = heading
            if (abs(self.heading) >= self.exit_angle_degrees * pi / 180
                    and self.distance >= self.min_distance):
                speed = min(self.exit_speed, c.max_speed)
                if not isfinite(speed) or speed <= 0:
                    raise ValueError('Invalid loop exit speed')
                print('Loop exit: angle=', self.heading * 180 / pi, 'distance=', self.distance)
                self.mode = 'exit'
                self.distance = 0.0
                self.started = now
                c.phase = 'cup_loop'
                c.status = 'Leaving loop toward CP5'
                c.left_setpoint.value = speed
                c.right_setpoint.value = speed
                return
            if ticks_diff(now, self.started) >= self.follow_timeout_ms:
                c.stop('Loop tracking timeout')
                return
            weights, white, black, line = c._read_track()
            good = (0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12)
            use_filter = (JUNCTION_FILTER_LEAD_DEGREES > 0
                          and self.distance >= self.min_distance
                          and abs(self.heading) >= max(0, self.exit_angle_degrees - JUNCTION_FILTER_LEAD_DEGREES) * pi / 180
                          and self.last_loop_centroid is not None)
            if use_filter:
                if not isfinite(JUNCTION_SENSOR_WINDOW_MM) or JUNCTION_SENSOR_WINDOW_MM <= 0:
                    raise ValueError('Invalid junction sensor window')
                if not self.junction_filter_active:
                    self.junction_filter_active = True
                    print('Loop junction: following near previous line')
                # Positions match TaskLine._line_from_weights: -24..24 mm.
                # Filter only this local sensor-reading list, not calibration.
                for i in good:
                    if abs((-24 + 4 * i) - self.last_loop_centroid) > JUNCTION_SENSOR_WINDOW_MM:
                        weights[i] = 0.0
                # The original line flag was computed from the unfiltered array.
                # Verify that the selected area contains an actual line reading.
                line = any(weights[i] >= c.line_threshold for i in good)
            wide = sum(weights[i] >= 0.50 for i in good) >= 8
            if wide:
                self.loss_started = None
            elif line:
                self.loss_started = None
                c._line_from_weights(weights)
                self.last_loop_centroid = c.centroid.value
            elif self.loss_started is None:
                self.loss_started = now
            elif ticks_diff(now, self.loss_started) >= self.line_loss_ms:
                c.stop('Line lost while tracking loop')
        elif self.mode == 'exit':
            if self.distance >= self.max_exit_distance or ticks_diff(now, self.started) >= self.exit_timeout_ms:
                c.stop('CP5 line not found after loop exit')
                return
            if self.distance >= self.blind_distance:
                weights, white, black, line = c._read_track()
                good = (0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12)
                wide = sum(weights[i] >= 0.50 for i in good) >= 8
                if line and not wide:
                    print('CP5 line acquired after loop exit')
                    from finish import Finish
                    self.finish = Finish(c)
                    self.finish.start(now)
                    self.mode = 'finish'
                    c._line_from_weights(weights)
