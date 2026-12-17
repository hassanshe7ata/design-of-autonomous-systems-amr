"""Minimal I2C access through /dev/i2c-N (no extra Python packages).

Used by md02_driver.py and mpu6050_driver.py on the Raspberry Pi.  Each
device opens its own file handle, so both nodes can share bus 1: the
kernel keeps every transfer whole.
"""

import fcntl
import os

I2C_SLAVE = 0x0703


class I2CDevice:
    def __init__(self, bus: int, address: int):
        path = f'/dev/i2c-{bus}'
        try:
            self.fd = os.open(path, os.O_RDWR)
        except OSError as e:
            raise OSError(f'{path}: {e.strerror}. Enable I2C (dtparam=i2c_arm=on) '
                          f'and add the user to the i2c group') from None
        fcntl.ioctl(self.fd, I2C_SLAVE, address)

    def write(self, register: int, data: bytes = b'') -> None:
        os.write(self.fd, bytes([register]) + bytes(data))

    def read(self, register: int, length: int) -> bytes:
        """Set the register pointer, then read `length` bytes."""
        os.write(self.fd, bytes([register]))
        data = os.read(self.fd, length)
        if len(data) != length:
            raise OSError(f'short I2C read: {len(data)} of {length} bytes')
        return data

    def close(self) -> None:
        os.close(self.fd)
