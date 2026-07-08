"""
MAX30105 Human Heart Rate Monitor (REVISED)
-------------------------------------------
Fixes the Raspberry Pi 32-byte I2C block read limitation by reading 
the FIFO buffer in 6-byte chunks. Includes a Debug Mode.
"""

import time
import collections
from smbus2 import SMBus

# ---------------------------------------------------------------------------
# Toggle this to True if you want to see raw sensor numbers instead of BPM
# ---------------------------------------------------------------------------
DEBUG_MODE = False

# ---------------------------------------------------------------------------
# I2C / Register constants
# ---------------------------------------------------------------------------
I2C_ADDRESS = 0x57

REG_FIFO_WR_PTR      = 0x04
REG_FIFO_OVF_CTR     = 0x05
REG_FIFO_RD_PTR      = 0x06
REG_FIFO_DATA        = 0x07
REG_FIFO_CONFIG      = 0x08
REG_MODE_CONFIG      = 0x09
REG_SPO2_CONFIG      = 0x0A
REG_LED1_PA          = 0x0C   # Red LED
REG_LED2_PA          = 0x0D   # IR LED
REG_MULTI_LED_CTRL1  = 0x11
REG_PART_ID          = 0xFF

# Tuning Configuration
RED_LED_AMPLITUDE = 0x2F    
IR_LED_AMPLITUDE  = 0x2F    
SAMPLE_RATE       = 0x01    # 100 samples/sec
PULSE_WIDTH       = 0x03    # 411 µs
ADC_RANGE         = 0x20    # 4096 nA
FIFO_AVG_SAMPLES  = 0x00    # No hardware averaging

def setup_sensor(bus: SMBus) -> None:
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x40) # Reset
    time.sleep(0.1)

    part_id = bus.read_byte_data(I2C_ADDRESS, REG_PART_ID)
    if part_id != 0x15:
        raise OSError(f"Unexpected part ID 0x{part_id:02X}. Check wiring.")

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x07)
    bus.write_byte_data(I2C_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE | PULSE_WIDTH)
    bus.write_byte_data(I2C_ADDRESS, REG_MULTI_LED_CTRL1, (0x02 << 4) | 0x01)
    
    bus.write_byte_data(I2C_ADDRESS, REG_LED1_PA, RED_LED_AMPLITUDE)
    bus.write_byte_data(I2C_ADDRESS, REG_LED2_PA, IR_LED_AMPLITUDE)

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR, 0x00)
    time.sleep(0.1)

def read_all_samples(bus: SMBus) -> list[tuple[int, int]]:
    """Drains the FIFO safely using 6-byte chunk reads to avoid Pi I2C limits."""
    wr_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR)
    num = (wr_ptr - rd_ptr) % 32
    if num == 0:
        return []

    samples = []
    for _ in range(num):
        try:
            # Read exactly 6 bytes (3 Red, 3 IR) per sample
            raw = bus.read_i2c_block_data(I2C_ADDRESS, REG_FIFO_DATA, 6)
            red = (raw[0] << 16 | raw[1] << 8 | raw[2]) & 0x3FFFF
            ir  = (raw[3] << 16 | raw[4] << 8 | raw[5]) & 0x3FFFF
            samples.append((red, ir))
        except OSError:
            break # Stop if we hit an I2C communication error
    return samples

def main() -> None:
    print("=" * 60)
    print(" MAX30105 Human Heart Rate Monitor (Revised)")
    print("=" * 60)
    
    dc_filter_w = 0.0
    smoothed_signal = 0.0
    history = collections.deque(maxlen=100)
    last_beat_time = time.time()
    bpm_buffer = collections.deque(maxlen=4)
    is_peak = False

    with SMBus(1) as bus:
        try:
            setup_sensor(bus)
        except OSError as e:
            print(f"I2C Error: {e}")
            return

        if DEBUG_MODE:
            print(f"{'Red Raw':<10} {'IR Raw':<10}")
        else:
            print(f"{'IR Raw':<10} {'Filtered Wave':<15} {'Status'}")
        print("-" * 60)

        try:
            while True:
                if bus.read_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR) > 0:
                    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR, 0x00)
                    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
                    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR, 0x00)

                samples = read_all_samples(bus)

                for red, ir in samples:
                    if DEBUG_MODE:
                        print(f"{red:<10} {ir:<10}")
                        continue

                    if ir < 10000: # Finger lifted
                        dc_filter_w = 0.0
                        smoothed_signal = 0.0
                        history.clear()
                        continue

                    # DSP Filters
                    alpha_dc = 0.95
                    dc_filter_w = ir + alpha_dc * dc_filter_w
                    ac_signal = dc_filter_w - ir

                    alpha_lp = 0.25
                    smoothed_signal = (alpha_lp * ac_signal) + ((1.0 - alpha_lp) * smoothed_signal)
                    
                    history.append(smoothed_signal)
                    if len(history) < 50:
                        continue

                    signal_max = max(history)
                    signal_min = min(history)
                    amplitude = signal_max - signal_min
                    threshold = signal_min + (amplitude * 0.5)

                    current_time = time.time()
                    if smoothed_signal > threshold and (current_time - last_beat_time) > 0.30:
                        if not is_peak:
                            is_peak = True
                            ibi = current_time - last_beat_time
                            last_beat_time = current_time
                            
                            if ibi > 0:
                                raw_bpm = 60.0 / ibi
                                if 30 <= raw_bpm <= 200:
                                    bpm_buffer.append(raw_bpm)
                                    avg_bpm = sum(bpm_buffer) / len(bpm_buffer)
                                    print(f"{ir:<10} {smoothed_signal:<15.1f} ❤️  {avg_bpm:.0f} BPM")
                    else:
                        if smoothed_signal < threshold:
                            is_peak = False

                time.sleep(0.02)

        except KeyboardInterrupt:
            print("\nStopped.")

if __name__ == "__main__":
    main()