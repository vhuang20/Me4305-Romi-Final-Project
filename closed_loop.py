from math import isfinite

PATCH_VERSION = "step4-small-fix-v1"


class ClosedLoop:

    def __init__(self, kp, min_volt, max_volt, ki=None):
        if not all(isfinite(v) for v in (min_volt, max_volt)) or min_volt > max_volt:
            raise ValueError("Invalid output limits")

        self.kp = kp
        self.ki = ki
        self.min_volt = min_volt
        self.max_volt = max_volt
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, reference, measurement, dt=0.0):
        kp = self.kp.value
        ki = 0.0 if self.ki is None else self.ki.value
        if (not isfinite(reference) or not isfinite(measurement)
                or not isfinite(dt) or not isfinite(kp) or not isfinite(ki)
                or dt < 0 or kp < 0 or ki < 0):
            raise ValueError("Invalid controller input")

        error = reference - measurement
        proportional = kp * error
        if ki == 0:
            self.reset()
        else:
            candidate = self.integral + ki * error * dt
            output = proportional + candidate
            if not ((output > self.max_volt and error > 0)
                    or (output < self.min_volt and error < 0)):
                self.integral = candidate

        output = proportional + self.integral
        return max(self.min_volt, min(self.max_volt, output))
