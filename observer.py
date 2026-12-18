"""Lab09 Tuning 2 observer, scalar implementation of the same Ao/Bo.

Install on Romi as observer.py; keep the Step 3 timing patch installed.
Km=3.65, tau=0.075 s, Ts=0.01 s. No controller gain changes.
State: velocity [rad/s], position [rad], disturbance [rad/s^2].
Read velocity() BEFORE update(), as in the existing taskmotor.py.
Avoids temporary matrix arrays, but does not guarantee allocation-free
execution or a timing improvement on MicroPython; repeat the timing test.
"""
from math import isfinite

TS = 0.01


class MotorObserver:
    def __init__(self):
        self.reset()

    def reset(self, position=0.0):
        self._velocity = 0.0
        self._position = float(position)
        self._disturbance = 0.0

    def velocity(self):
        return self._velocity

    def update(self, limited_voltage, measured_position):
        # Ao*x + Bo*[u, y] regrouped as Ad*x + Bd*u + L*(y-position).
        # Each next state uses the OLD state, including the same innovation.
        velocity = self._velocity
        position = self._position
        disturbance = self._disturbance
        innovation = measured_position - position
        next_velocity = (0.87517331904294748 * velocity
                         + 0.0093620010717789422 * disturbance
                         + 0.45561738549324171 * limited_voltage
                         + 10.155218749800699 * innovation)
        next_position = (position + 0.0093620010717789422 * velocity
                         + 4.7849919616579449e-05 * disturbance
                         + 0.0023286960880068656 * limited_voltage
                         + 0.58577869448668962 * innovation)
        next_disturbance = disturbance + 180.45931891809477 * innovation
        if not (isfinite(next_velocity) and isfinite(next_position)
                and isfinite(next_disturbance)):
            raise ValueError('Nonfinite observer state')
        self._velocity = next_velocity
        self._position = next_position
        self._disturbance = next_disturbance
