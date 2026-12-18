from pyb import Pin
left_enable = Pin(Pin.cpu.A2, Pin.OUT_PP, value=0)
right_enable = Pin(Pin.cpu.B5, Pin.OUT_PP, value=0)

from line_sensor import LineSensor
sensor = LineSensor()
print(sensor.read_raw())