from pyb import ADC, Pin


class LineSensor:

    def __init__(self):
        # Printed Pololu channel numbers, in reading order.
        self.channels = list(range(1, 14))

        # Corresponding MCU pins for sensor outputs 1–13.
        pins = (
            Pin.cpu.C1, Pin.cpu.C4, Pin.cpu.C0,
            Pin.cpu.B1, Pin.cpu.C2, Pin.cpu.B0,
            Pin.cpu.C3, Pin.cpu.A7, Pin.cpu.C5,
            Pin.cpu.A6, Pin.cpu.A0, Pin.cpu.A4,
            Pin.cpu.A1
        )

        self.adcs = tuple(ADC(pin) for pin in pins)

        # Turn on both emitter groups.
        self.ctrl_odd = Pin(Pin.cpu.B8, Pin.OUT_PP, value=1)
        self.ctrl_even = Pin(Pin.cpu.B9, Pin.OUT_PP, value=1)

        self.samples = 10

    def read_raw(self):
        """Return 13 averaged ADC readings in sensor channel order."""
        totals = [0.0] * 13

        for _ in range(self.samples):
            for i, adc in enumerate(self.adcs):
                totals[i] += adc.read()

        return [total / self.samples for total in totals]

    def read_normalized(self):
        """Return 13 calibrated weights between 0 and 1."""
        readings = self.read_raw()
        weights = []

        for i in range(13):
            weight = (
                (readings[i] - self.white[i])
                / (self.black[i] - self.white[i])
            )

            weight = min(1, max(0, weight))
            weights.append(weight)

        return weights

    def read_centroid(self):
        centroid = 0
        total_weight = 0
        positions = range(-24, 25, 4)
        weights = self.read_normalized()
        for i in range(13):
            weight = weights[i]
            centroid += (positions[i] * weight)
            total_weight += weight
        if total_weight == 0:
            return None
        return centroid / total_weight