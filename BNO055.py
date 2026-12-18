from micropython import const
from struct import calcsize, unpack_from, pack

class BNO055:
    DEV_ADDR = const(0x28)

    class reg:
        EUL_HEADING_MSB = (const(0x1B), b"<B")
        EUL_HEADING_LSB = (const(0x1A), b"<B")
        EUL_HEADING = (const(0x1A), b"<h")
        EUL_DATA_ALL = (const(0x1A), b"<hhh")
        GYR_DATA_ALL        =   (const(0x14), b"<hhh")
        CALIB_STAT  =   (const(0x35), b"B")
        OPR_MODE            =   (const(0x3D), b"B")
        CALIBRATION_DATA    =   (const(0x55), "22B")

    def __init__(self, i2c):
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))

    def _read_reg(self, reg):
        # Determine number of bytes to read
        length = calcsize(reg[1])

        # Create a memoryview object of the right size
        buf = memoryview(self._buf)[:length]

        # Read from the I2C bus into the memoryview
        self._i2c.readfrom_mem_into(self.DEV_ADDR, reg[0], buf)

        # Unpack the bytes into a tuple
        return unpack_from(reg[1], buf)
    
    def _write_reg(self, reg, values):
        
        if not isinstance(values, (tuple, list)):
            values = (values,)
        data = pack(reg[1], *values)
        self._i2c.writeto_mem(self.DEV_ADDR, reg[0], data)

    def euler(self):
        head, roll, pitch = self._read_reg(BNO055.reg.EUL_DATA_ALL)
        return (head / 16, roll / 16, pitch / 16)

    def set_mode(self, mode):
        self._write_reg(BNO055.reg.OPR_MODE, mode)

    def calibration_status(self):
        status = self._read_reg(BNO055.reg.CALIB_STAT)[0]
        return {
            'sys': (status >>6) & 0x03,
            'gyro': (status >>4) & 0x03,
            'accel': (status >>2) & 0x03,
            'mag': status & 0x03
        }

    def get_calibration_data(self):
        length = 22
        buf = bytearray(length)
        self._i2c.readfrom_mem_into(self.DEV_ADDR, BNO055.reg.CALIBRATION_DATA[0], buf)
        return buf

    def set_calibration_data(self, data):
        if len(data) != 22:
            raise ValueError("Calibration data must be 22 bytes long")
        self._i2c.writeto_mem(self.DEV_ADDR, BNO055.reg.CALIBRATION_DATA[0], bytes(data))

    def angular_velocity(self):
        x, y, z = self._read_reg(BNO055.reg.GYR_DATA_ALL)
        return (x / 16, y / 16, z / 16)