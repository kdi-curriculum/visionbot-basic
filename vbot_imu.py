# Minimal MPU6050 access for visionbot-basic: gyro Z for heading, accelerometer for later steps.
# Register setup follows rnd/tools/main_ble.py, measured on the robot 13-14/10/2026:
#   - DLPF 44 Hz (reg 0x1A = 3): without the filter, vibration aliases into the gyro and the
#     integrated heading drifted 8 degrees on 13/10.
#   - gyro range +-1000 deg/s (reg 0x1B = 0x10), 32.8 LSB per deg/s.
# Gyro Z on the Vision Bot is positive when the robot turns counter-clockwise (seen from above).
from machine import SoftI2C, Pin
from setting import SCL_PIN, SDA_PIN

MPU_ADDR = 0x68
GYRO_LSB_PER_DPS = 32.8
ACCEL_LSB_PER_G = 16384


def _s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v > 32767 else v


class Mpu6050:
    def __init__(self, addr=MPU_ADDR):
        self.addr = addr
        self.i2c = SoftI2C(scl=Pin(SCL_PIN), sda=Pin(SDA_PIN), freq=400000)
        self.configure()
        self._buf2 = bytearray(2)
        self._buf6 = bytearray(6)

    def configure(self):
        # Every register we rely on. Also called at each setup(): after a power glitch the chip is asleep again
        # (reg 0x6B = 0x40) with its filter and range reset, and returns a constant reading.
        self.i2c.writeto_mem(self.addr, 0x6B, b'\x00')  # wake up
        self.set_filter(True)
        self.i2c.writeto_mem(self.addr, 0x1B, b'\x10')  # gyro +-1000 deg/s

    def set_filter(self, on):
        # on: 44 Hz low pass (driving). off: no filter (gripper stall detection in step 2 uses this mode).
        self.i2c.writeto_mem(self.addr, 0x1A, b'\x03' if on else b'\x00')

    def gyro_z_raw(self):
        self.i2c.readfrom_mem_into(self.addr, 0x47, self._buf2)
        return _s16(self._buf2[0], self._buf2[1])

    def accel_raw(self):
        b = self._buf6
        self.i2c.readfrom_mem_into(self.addr, 0x3B, b)
        return _s16(b[0], b[1]), _s16(b[2], b[3]), _s16(b[4], b[5])
