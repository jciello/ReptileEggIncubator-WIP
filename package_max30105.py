"""
package_max30105.py — local CircuitPython-style MAX30105 driver
"""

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
_REG_LED1_PA      = 0x0C   # Red LED amplitude
_REG_LED2_PA      = 0x0D   # IR LED amplitude
_REG_LED3_PA      = 0x0E   # Green LED amplitude (MAX30105 only)
_REG_MULTI_LED1   = 0x11   # multi-LED slot 2 (bits 6:4) and slot 1 (bits 2:0)
_REG_MULTI_LED2   = 0x12   # multi-LED slot 4 (bits 6:4) and slot 3 (bits 2:0)
_REG_PART_ID      = 0xFF

_EXPECTED_PART_ID = 0x15

# Hardware sample averaging. The ADC runs at 100 samples/s and the chip averages SAMPLE_AVERAGE of them
# into each FIFO entry, so the FIFO fills at 100 / SAMPLE_AVERAGE samples/s (25/s at 4). The FIFO is 32 deep and
# holds 1.28 s, so a poll PERIOD (start of one sweep to the start of the next, sleep included) of ~0.5 s never overflows. Averaging also cuts noise ~2x. Keep in sync with HB_FS in sensor.py
SAMPLE_AVERAGE   = 4                      
SAMPLE_RATE_HZ   = 100 // SAMPLE_AVERAGE  # effective rate of the FIFO stream
_SMP_AVE_BITS    = {1: 0, 2: 1, 4: 2, 8: 3, 16: 4, 32: 5}[SAMPLE_AVERAGE]

# Minimal MAX30105 driver. Construct with any CircuitPython style I2C bus, including a TCA9548A multiplexer channel.
class MAX30105:
    def __init__(self, i2c_bus, address: int = _ADDRESS):
        self.i2c_device = I2CDevice(i2c_bus, address)
        self._led_mode = 2   # default Red + IR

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
        """
        Reset and configure the sensor with proper defaults. checks the part ID and raises OSError if it doesn't match.
        `sleep` is called for the ~0.3 s of settling delays; a caller that holds a shared bus lock can pass a function
        that releases the lock while waiting, so the other devices on the bus are not blocked for that time.
        """
        part_id = self._read_reg(_REG_PART_ID)
        if part_id != _EXPECTED_PART_ID:
            raise OSError(
                f"Unexpected MAX30105 part ID 0x{part_id:02X} "
                f"(expected 0x{_EXPECTED_PART_ID:02X}) — check wiring/mux channel"
            )

        self._write_reg(_REG_MODE_CONFIG, 0x40) #soft reset
        sleep(0.1) 

        # FIFO hardware averaging (bits 7 to 5) and rollover enabled (bit 4)
        self._write_reg(_REG_FIFO_CONFIG, (_SMP_AVE_BITS << 5) | 0x10)

        # Default to Heart Rate mode (Red LED only) until set_led_mode() is called with something else.
        # _led_mode must follow the hardware here, or read_fifo() would size its reads for the wrong mode.
        self._write_reg(_REG_MODE_CONFIG, 0x02)
        self._led_mode = 1

        # SpO2 config with 18 bit ADC resolution, 100 samples/sec and 411us pulse width
        self._write_reg(_REG_SPO2_CONFIG, 0x27)

        self._write_reg(_REG_FIFO_WR_PTR,  0x00)
        self._write_reg(_REG_FIFO_OVF_CTR, 0x00)
        self._write_reg(_REG_FIFO_RD_PTR,  0x00)
        sleep(0.1)

    def set_led_mode(self, mode: int) -> None:
        """1 = Red only, 2 = Red + IR, 3 = Red + IR + Green (MAX30105 only)."""
        if mode not in (1, 2, 3):
            raise ValueError("LED mode must be 1 (Red), 2 (Red+IR) or 3 (Red+IR+Green), got %r" % (mode,))
        if mode == 3:
            # Multi-LED mode fires nothing until each time slot is assigned an LED (1 = Red, 2 = IR, 3 = Green).
            self._write_reg(_REG_MULTI_LED1, (2 << 4) | 1)
            self._write_reg(_REG_MULTI_LED2, 3)
        self._led_mode = mode
        reg_value = 0x02 if mode == 1 else 0x03 if mode == 2 else 0x07
        self._write_reg(_REG_MODE_CONFIG, reg_value)
        # Turn LEDs on at a safe starting amplitude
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
        # Red only = 3 bytes/sample, Red+IR = 6 and Red+IR+Green = 9
        return {1: 3, 2: 6, 3: 9}.get(self._led_mode, 6)

    def read_fifo(self):
        """
        Drain every sample waiting in the FIFO in as few I2C transactions as possible.
        Returns (ir_samples, overflowed): raw IR values oldest-first, and whether the FIFO had
        wrapped.
        """
        # WR_PTR (0x04), OVF_COUNTER (0x05) and RD_PTR (0x06) are neighbours, so one 3 byte read replaces three
        # separate transactions. On a multiplexed bus every transaction also costs a channel select, so this roughly
        # halves how long each egg holds the shared I2C bus.
        ptrs = self._read_block(_REG_FIFO_WR_PTR, 3)
        wr, overflowed, rd = ptrs[0], ptrs[1] > 0, ptrs[2]
        n = (wr - rd) & 0x1F
        if n == 0 and overflowed:
            n = 32
        bps = self._bytes_per_sample()
        off = 0 if self._led_mode == 1 else 3
        out = []
        while n > 0:
            c = min(n, 30 // bps)              # <=30 bytes per transaction (5 samples at 6 B, 3 at 9 B)
            block = self._read_block(_REG_FIFO_DATA, c * bps)
            for i in range(c):
                b = block[i * bps + off: i * bps + off + 3]
                out.append((b[0] << 16 | b[1] << 8 | b[2]) & 0x3FFFF)
            n -= c
        if overflowed:
            # The counter saturates and stays non zero, so without this every later read looks like another
            # overflow. Clearing it makes the flag mean "samples were lost since the last read".
            try:
                self._write_reg(_REG_FIFO_OVF_CTR, 0x00)
            except Exception:
                pass
        return out, overflowed

    @property
    def ir(self) -> int:
        """
        Oldest UNREAD raw IR sample in the FIFO (not the newest), or 0 if nothing is waiting. Reading it CONSUMES that
        sample, so do not use it on a sensor that read_fifo() is also draining (sensor.py's heartbeat thread): it would
        steal samples from the stream and leave gaps. Use read_fifo() instead.
        In Red-only mode it returns the Red value instead.
        """
        wr = self._read_reg(_REG_FIFO_WR_PTR)
        rd = self._read_reg(_REG_FIFO_RD_PTR)
        if wr == rd:
            return 0

        n = self._bytes_per_sample()
        data = self._read_block(_REG_FIFO_DATA, n)

        if self._led_mode == 1:
            # Red only has no IR channel, so return the Red value instead of silently returning 0
            return (data[0] << 16 | data[1] << 8 | data[2]) & 0x3FFFF
        # Red+IR (or Red+IR+Green) has IR as the second field of 3 bytes
        return (data[3] << 16 | data[4] << 8 | data[5]) & 0x3FFFF

    @property
    def red(self) -> int:
        """Oldest unread raw Red sample (consumed by the read; see ir). Returns 0 if none waiting."""
        wr = self._read_reg(_REG_FIFO_WR_PTR)
        rd = self._read_reg(_REG_FIFO_RD_PTR)
        if wr == rd:
            return 0
        n = self._bytes_per_sample()
        data = self._read_block(_REG_FIFO_DATA, n)
        return (data[0] << 16 | data[1] << 8 | data[2]) & 0x3FFFF