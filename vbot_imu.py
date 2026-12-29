# Minimal MPU6050 access for visionbot-basic: gyro Z for heading.
# Register setup follows rnd/tools/main_ble.py, measured on the robot 13-14/10/2026:
#   - DLPF 44 Hz (reg 0x1A = 3): without the filter, vibration aliases into the gyro and the
#     integrated heading drifted 8 degrees on 13/10.
#   - gyro range +-1000 deg/s (reg 0x1B = 0x10), 32.8 LSB per deg/s.
# Gyro Z on the Vision Bot is positive when the robot turns counter-clockwise (seen from above).
from machine import SoftI2C, Pin
from setting import SCL_PIN, SDA_PIN

MPU_ADDR = 0x68
GYRO_LSB_PER_DPS = 32.8


def _s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v > 32767 else v


class Mpu6050:
    def __init__(self, addr=MPU_ADDR):
        self.addr = addr
        self.i2c = SoftI2C(scl=Pin(SCL_PIN), sda=Pin(SDA_PIN), freq=400000)
        self.configure()
        self._buf2 = bytearray(2)

    def configure(self):
        # Every register we rely on. Also called at each setup(): after a power glitch the chip is asleep again
        # (reg 0x6B = 0x40) with its filter and range reset, and returns a constant reading.
        self.i2c.writeto_mem(self.addr, 0x6B, b'\x00')  # wake up
        self.i2c.writeto_mem(self.addr, 0x1A, b'\x03')  # 44 Hz low pass
        self.i2c.writeto_mem(self.addr, 0x1B, b'\x10')  # gyro +-1000 deg/s

    def gyro_z_raw(self):
        self.i2c.readfrom_mem_into(self.addr, 0x47, self._buf2)
        return _s16(self._buf2[0], self._buf2[1])
