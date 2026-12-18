from pyb import Pin, Timer

class MotorDriver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin, nslp_Pin: Pin, tim: Timer, chan: int):

        # Store a copy of each input parameter as an attribute
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)
        self._nslp_pin = Pin(nslp_Pin, mode=Pin.OUT_PP)
        self._pwm_chan = tim.channel(chan, pin=pwm_pin, mode=Timer.PWM, pulse_width_percent=0)
                                              
    def enable(self):
        self._nslp_pin.high()

    def disable(self):
        self._nslp_pin.low()
        self.set_effort(0)

    def stop(self):
        self.set_effort(0)
        
        
    def set_effort(self, effort: float):
        effort = -effort  # Reverse both motors' physical direction.
        if effort < 0:
            self._dir_pin.low()
            effort = -effort
        else:
            self._dir_pin.high()
        self._pwm_chan.pulse_width_percent(effort)
