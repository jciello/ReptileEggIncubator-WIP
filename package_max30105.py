# Minimal driver for the MAX30105 heartbeat sensor over I2C.

import time

from adafruit_bus_device.i2c_device import I2CDevice

_ADDRESS = 0x57

_REG_FIFO_WR_PTR  = 0x04
_REG_FIFO_OVF_CTR = 0x05
_REG_FIFO_RD_PTR  = 0x06
_REG_FIFO_DATA    = 0x07
_REG_FIFO_CONFIG  = 0x08
_REG_MODE_CONFIG  = 0x09
_REG_SPO2_CONFIG  = 0x0A
_REG_LED1_PA      = 0x0C
_REG_LED2_PA      = 0x0D
_REG_LED3_PA      = 0x0E
_REG_MULTI_LED1   = 0x11
_REG_MULTI_LED2   = 0x12
_REG_PART_ID      = 0xFF

_EXPECTED_PART_ID = 0x15

SAMPLE_AVERAGE   = 4                      
SAMPLE_RATE_HZ   = 100 // SAMPLE_AVERAGE
_SMP_AVE_BITS    = {1: 0, 2: 1, 4: 2, 8: 3, 16: 4, 32: 5}[SAMPLE_AVERAGE]

class MAX30105:
    def __init__(self, i2c_bus, address: int = _ADDRESS):
        self.i2c_device = I2CDevice(i2c_bus, address)
        self._led_mode = 2

    def _write_reg(self, reg: int, value: int) -> None:
        with self.i2c_device as i2c:
            i2c.write(bytes([reg, value & 0xFF]))

    def _read_reg(self, reg: int) -> int:
        result = bytearray(1)
        with self.i2c_device as i2c:
            i2c.write_then_readinto(bytes([reg]), result)
        return result[0]

    def _read_block(self, reg: int, length: int) -> bytearray:
        result = bytearray(length)
        with self.i2c_device as i2c:
            i2c.write_then_readinto(bytes([reg]), result)
        return result

    
    def setup(self, sleep=time.sleep) -> None:
        part_id = self._read_reg(_REG_PART_ID)
        if part_id != _EXPECTED_PART_ID:
            raise OSError(
                f"Unexpected MAX30105 part ID 0x{part_id:02X} "
                f"(expected 0x{_EXPECTED_PART_ID:02X}) — check wiring/mux channel"
            )

        self._write_reg(_REG_MODE_CONFIG, 0x40)
        sleep(0.1) 

        self._write_reg(_REG_FIFO_CONFIG, (_SMP_AVE_BITS << 5) | 0x10)

        self._write_reg(_REG_MODE_CONFIG, 0x02)
        self._led_mode = 1

        self._write_reg(_REG_SPO2_CONFIG, 0x27)

        self._write_reg(_REG_FIFO_WR_PTR,  0x00)
        self._write_reg(_REG_FIFO_OVF_CTR, 0x00)
        self._write_reg(_REG_FIFO_RD_PTR,  0x00)
        sleep(0.1)

    def set_led_mode(self, mode: int) -> None:
        if mode not in (1, 2, 3):
            raise ValueError("LED mode must be 1 (Red), 2 (Red+IR) or 3 (Red+IR+Green), got %r" % (mode,))
        if mode == 3:
            self._write_reg(_REG_MULTI_LED1, (2 << 4) | 1)
            self._write_reg(_REG_MULTI_LED2, 3)
        self._led_mode = mode
        reg_value = 0x02 if mode == 1 else 0x03 if mode == 2 else 0x07
        self._write_reg(_REG_MODE_CONFIG, reg_value)
        self._write_reg(_REG_LED1_PA, 0x1F)
        if mode >= 2:
            self._write_reg(_REG_LED2_PA, 0x1F)
        if mode == 3:
            self._write_reg(_REG_LED3_PA, 0x1F)

    def set_pulse_amplitude_red(self, value: int) -> None:
        self._write_reg(_REG_LED1_PA, value & 0xFF)

    def set_pulse_amplitude_ir(self, value: int) -> None:
        self._write_reg(_REG_LED2_PA, value & 0xFF)

    def _bytes_per_sample(self) -> int:
        return {1: 3, 2: 6, 3: 9}.get(self._led_mode, 6)

    # Reads all waiting samples in chunks and returns the IR values, plus whether
    # samples were lost to overflow.
    def read_fifo(self):
        ptrs = self._read_block(_REG_FIFO_WR_PTR, 3)
        wr, overflowed, rd = ptrs[0], ptrs[1] > 0, ptrs[2]
        n = (wr - rd) & 0x1F
        if n == 0 and overflowed:
            n = 32
        bps = self._bytes_per_sample()
        off = 0 if self._led_mode == 1 else 3
        out = []
        while n > 0:
            c = min(n, 30 // bps)
            block = self._read_block(_REG_FIFO_DATA, c * bps)
            for i in range(c):
                b = block[i * bps + off: i * bps + off + 3]
                out.append((b[0] << 16 | b[1] << 8 | b[2]) & 0x3FFFF)
            n -= c
        if overflowed:
            try:
                self._write_reg(_REG_FIFO_OVF_CTR, 0x00)
            except Exception:
                pass
        return out, overflowed

    @property
    def ir(self) -> int:
        wr = self._read_reg(_REG_FIFO_WR_PTR)
        rd = self._read_reg(_REG_FIFO_RD_PTR)
        if wr == rd:
            return 0

        n = self._bytes_per_sample()
        data = self._read_block(_REG_FIFO_DATA, n)

        if self._led_mode == 1:
            return (data[0] << 16 | data[1] << 8 | data[2]) & 0x3FFFF
        return (data[3] << 16 | data[4] << 8 | data[5]) & 0x3FFFF

    @property
    def red(self) -> int:
        wr = self._read_reg(_REG_FIFO_WR_PTR)
        rd = self._read_reg(_REG_FIFO_RD_PTR)
        if wr == rd:
            return 0
        n = self._bytes_per_sample()
        data = self._read_block(_REG_FIFO_DATA, n)
        return (data[0] << 16 | data[1] << 8 | data[2]) & 0x3FFFF