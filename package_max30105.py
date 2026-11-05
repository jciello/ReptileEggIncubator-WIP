"""
package_max30105.py — local MAX30105 driver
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
_REG_PART_ID      = 0xFF

_EXPECTED_PART_ID = 0x15

# Hardware sample averaging. The ADC runs at 100 samples/s (see SPO2 config
# below) and the chip averages SAMPLE_AVERAGE of them into each FIFO entry,
# so the FIFO fills at 100 / SAMPLE_AVERAGE samples/s. At 4 that is 25/s:
# the 32-deep FIFO then holds 1.28 s of data, so the poll loop can read it
# every ~0.5 s without ever overflowing, whatever the I2C timing. (At the raw
# 100/s the FIFO overflows after 0.32 s and polling once a second threw away
# ~70% of the data.) Averaging also cuts noise by ~2x. Keep this in sync
# with HB_FS in sensor.py.
SAMPLE_AVERAGE   = 4                      # 1, 2, 4, 8, 16 or 32
SAMPLE_RATE_HZ   = 100 // SAMPLE_AVERAGE  # effective rate of the FIFO stream
_SMP_AVE_BITS    = {1: 0, 2: 1, 4: 2, 8: 3, 16: 4, 32: 5}[SAMPLE_AVERAGE]


class MAX30105:
    """
    Minimal MAX30105 driver. Construct with any CircuitPython-style I2C
    bus object — including a TCA9548A/PCA9548A mux channel — exactly like
    every other Adafruit device driver:

        mux = adafruit_tca9548a.TCA9548A(i2c, address=0x70)
        sensor = MAX30105(mux[egg_id])
    """

    def __init__(self, i2c_bus, address: int = _ADDRESS):
        self.i2c_device = I2CDevice(i2c_bus, address)
        self._led_mode = 2   # default Red + IR; set_led_mode() may change this

    # ------------------------------------------------------------------
    # Low-level register helpers (standard Adafruit I2CDevice pattern)
    # ------------------------------------------------------------------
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

    # ------------------------------------------------------------------
    # Public API — matches exactly what sensor.py calls
    # ------------------------------------------------------------------
    def setup(self) -> None:
        """Reset and configure the sensor with sane defaults."""
        part_id = self._read_reg(_REG_PART_ID)
        if part_id != _EXPECTED_PART_ID:
            raise OSError(
                f"Unexpected MAX30105 part ID 0x{part_id:02X} "
                f"(expected 0x{_EXPECTED_PART_ID:02X}) — check wiring/mux channel"
            )

        # Soft reset
        self._write_reg(_REG_MODE_CONFIG, 0x40)
        time.sleep(0.1)

        # FIFO: hardware averaging (bits 7:5), rollover enabled (bit 4)
        self._write_reg(_REG_FIFO_CONFIG, (_SMP_AVE_BITS << 5) | 0x10)

        # Default to Heart Rate mode (Red LED only) until set_led_mode()
        # is called with something else.
        self._write_reg(_REG_MODE_CONFIG, 0x02)

        # SpO2 config: 18-bit ADC resolution, 100 samples/sec, 411us pulse width
        self._write_reg(_REG_SPO2_CONFIG, 0x27)

        # Reset FIFO pointers
        self._write_reg(_REG_FIFO_WR_PTR,  0x00)
        self._write_reg(_REG_FIFO_OVF_CTR, 0x00)
        self._write_reg(_REG_FIFO_RD_PTR,  0x00)
        time.sleep(0.1)

    def set_led_mode(self, mode: int) -> None:
        """1 = Red only, 2 = Red + IR, 3 = Red + IR + Green (MAX30105 only)."""
        self._led_mode = mode
        reg_value = 0x02 if mode == 1 else 0x03 if mode == 2 else 0x07
        self._write_reg(_REG_MODE_CONFIG, reg_value)
        # Turn LEDs on at a safe starting amplitude; sensor.py's AGC loop
        # adjusts these further at runtime via the setters below.
        self._write_reg(_REG_LED1_PA, 0x1F)
        if mode >= 2:
            self._write_reg(_REG_LED2_PA, 0x1F)

    def set_pulse_amplitude_red(self, value: int) -> None:
        self._write_reg(_REG_LED1_PA, value & 0xFF)

    def set_pulse_amplitude_ir(self, value: int) -> None:
        self._write_reg(_REG_LED2_PA, value & 0xFF)

    def _bytes_per_sample(self) -> int:
        # Red only = 3 bytes/sample; Red+IR = 6; Red+IR+Green = 9
        return {1: 3, 2: 6, 3: 9}.get(self._led_mode, 6)

    def read_fifo(self):
        """
        Drains EVERY sample currently waiting in the FIFO in as few I2C
        transactions as possible. Returns (ir_samples, overflowed):
        ir_samples is a list of raw IR values oldest-first, overflowed is
        True if the FIFO had already wrapped (samples were lost, so the
        stream is discontinuous). Samples are produced at SAMPLE_RATE_HZ
        (100 / SAMPLE_AVERAGE per second), so callers can timestamp sample i
        as i / SAMPLE_RATE_HZ s rather than by when it happened to be read.
        """
        wr = self._read_reg(_REG_FIFO_WR_PTR)
        rd = self._read_reg(_REG_FIFO_RD_PTR)
        overflowed = self._read_reg(_REG_FIFO_OVF_CTR) > 0
        n = (wr - rd) & 0x1F
        if n == 0 and overflowed:
            n = 32
        bps = self._bytes_per_sample()
        off = 0 if self._led_mode == 1 else 3
        out = []
        while n > 0:
            c = min(n, 5)                      # <=30 bytes per transaction
            block = self._read_block(_REG_FIFO_DATA, c * bps)
            for i in range(c):
                b = block[i * bps + off: i * bps + off + 3]
                out.append((b[0] << 16 | b[1] << 8 | b[2]) & 0x3FFFF)
            n -= c
        return out, overflowed

    @property
    def ir(self) -> int:
        """
        Latest raw IR sample from the FIFO. Returns 0 if no new sample is
        waiting (matches the "just poll .ir every loop" usage pattern in
        sensor.py's _heartbeat_loop).
        """
        wr = self._read_reg(_REG_FIFO_WR_PTR)
        rd = self._read_reg(_REG_FIFO_RD_PTR)
        if wr == rd:
            return 0

        n = self._bytes_per_sample()
        data = self._read_block(_REG_FIFO_DATA, n)

        if self._led_mode == 1:
            # Red only — no IR channel available, return the Red value instead
            # of silently returning 0 (better than nothing for presence checks).
            return (data[0] << 16 | data[1] << 8 | data[2]) & 0x3FFFF
        # Red+IR (or Red+IR+Green): IR is the second 3-byte field
        return (data[3] << 16 | data[4] << 8 | data[5]) & 0x3FFFF

    @property
    def red(self) -> int:
        """Latest raw Red sample from the FIFO. Returns 0 if none waiting."""
        wr = self._read_reg(_REG_FIFO_WR_PTR)
        rd = self._read_reg(_REG_FIFO_RD_PTR)
        if wr == rd:
            return 0
        n = self._bytes_per_sample()
        data = self._read_block(_REG_FIFO_DATA, n)
        return (data[0] << 16 | data[1] << 8 | data[2]) & 0x3FFFF