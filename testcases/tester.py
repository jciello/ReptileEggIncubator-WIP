"""
MAX30105 Raw IR Diagnostic Script
----------------------------------
No pulse detection, no baseline, no thresholds — just raw numbers so we can
see what's actually happening at the sensor before tuning anything.

Run this and report back, for EACH of these conditions:
  1. Nothing near the sensor at all (baseline ambient reading)
  2. Finger/egg at your working distance, held still
  3. Finger/egg at your working distance, moving slightly

Press Ctrl+C to stop.
"""

import time
from smbus2 import SMBus

I2C_ADDRESS = 0x57

REG_FIFO_WR_PTR     = 0x04
REG_FIFO_OVF_CTR    = 0x05
REG_FIFO_RD_PTR     = 0x06
REG_FIFO_DATA       = 0x07
REG_FIFO_CONFIG     = 0x08
REG_MODE_CONFIG     = 0x09
REG_SPO2_CONFIG     = 0x0A
REG_LED1_PA         = 0x0C
REG_LED2_PA         = 0x0D
REG_MULTI_LED_CTRL1 = 0x11
REG_PART_ID         = 0xFF

IR_LED_AMPLITUDE = 0xFF   # max, for this diagnostic
SAMPLE_RATE      = 0x00
PULSE_WIDTH      = 0x03
ADC_RANGE        = 0x20
FIFO_AVG_SAMPLES = 0x00


def setup_sensor(bus):
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)

    part_id = bus.read_byte_data(I2C_ADDRESS, REG_PART_ID)
    print(f"Part ID: 0x{part_id:02X} (expect 0x15)")

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x07)
    bus.write_byte_data(I2C_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE | PULSE_WIDTH)
    bus.write_byte_data(I2C_ADDRESS, REG_MULTI_LED_CTRL1, 0x02)
    bus.write_byte_data(I2C_ADDRESS, REG_LED2_PA, IR_LED_AMPLITUDE)
    bus.write_byte_data(I2C_ADDRESS, REG_LED1_PA, 0x00)

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR, 0x00)
    time.sleep(0.1)

    # Read back what actually got written, to catch silent write failures
    led2 = bus.read_byte_data(I2C_ADDRESS, REG_LED2_PA)
    mode = bus.read_byte_data(I2C_ADDRESS, REG_MODE_CONFIG)
    ctrl1 = bus.read_byte_data(I2C_ADDRESS, REG_MULTI_LED_CTRL1)
    print(f"Mode reg readback: 0x{mode:02X} (expect 0x07)")
    print(f"LED2_PA readback : 0x{led2:02X} (expect 0x{IR_LED_AMPLITUDE:02X})")
    print(f"CTRL1 readback   : 0x{ctrl1:02X} (expect 0x02)")
    print()


def get_num_samples_available(bus):
    wr_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR)
    return (wr_ptr - rd_ptr) % 32


def read_all_samples(bus):
    num = get_num_samples_available(bus)
    if num == 0:
        return []
    raw = bus.read_i2c_block_data(I2C_ADDRESS, REG_FIFO_DATA, num * 3)
    samples = []
    for i in range(num):
        offset = i * 3
        ir = (raw[offset] << 16 | raw[offset + 1] << 8 | raw[offset + 2]) & 0x3FFFF
        samples.append(ir)
    return samples


def main():
    with SMBus(1) as bus:
        setup_sensor(bus)
        print("Streaming raw IR (18-bit max ~262143). Ctrl+C to stop.\n")
        try:
            while True:
                for ir in read_all_samples(bus):
                    print(f"IR raw: {ir:>7}")
                time.sleep(0.05)
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()