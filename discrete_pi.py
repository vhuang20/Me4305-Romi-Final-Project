"""Lab09 discrete PI: current-state output, gated per-sample error sum."""
class DiscretePI:
    def __init__(self, kp, min_volt, max_volt, ki):
        self.kp, self.ki = kp, ki
        self.min_volt, self.max_volt = min_volt, max_volt
        if not min_volt < max_volt:
            raise ValueError("Invalid voltage bounds")
        self.reset()

    def reset(self):
        self.integral = 0.0  # Raw error sum, NOT integral voltage or error*dt.

    def update(self, reference, measurement, dt=0.0):
        # dt retained for taskmotor compatibility; NEVER multiply sum by dt.
        kp, ki = self.kp.value, self.ki.value
        for value in (reference, measurement, kp, ki, self.integral):
            if value != value or value == float("inf") or value == -float("inf"):
                raise ValueError("Nonfinite PI input/state")
        if kp < 0 or ki < 0:
            raise ValueError("PI gains must be nonnegative")
        error = reference - measurement
        requested = kp * error + ki * self.integral
        limited = min(self.max_volt, max(self.min_volt, requested))
        # Command uses I[k]. Gate computes I[k+1].
        if error * (requested - limited) <= 0:
            self.integral += error
        return limited
