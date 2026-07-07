"""
MAX30105 Egg Heartbeat / Pulse Test Script
------------------------------------------
Uses IR LED only to detect embryo movement / heartbeat through the egg shell.
Prints raw IR values, a simple rolling baseline, and flags when a pulse peak
is detected above the threshold.

Wiring (Pi 3B):
  VIN  → 3.3V (Pin 1)
  GND  → GND  (Pin 6)
  SDA  → GPIO2/SDA (Pin 3)
  SCL  → GPIO3/SCL (Pin 5)
  INT  → not used in this test

Enable I2C first:  sudo raspi-config → Interface Options → I2C → Yes
Install deps:      pip install smbus2
"""

import time
import collections
from smbus2 import SMBus

# ---------------------------------------------------------------------------
# I2C / Register constants
# ---------------------------------------------------------------------------
I2C_ADDRESS = 0x57

REG_INTR_STATUS_1 = 0x00
REG_INTR_ENABLE_1 = 0x02
REG_FIFO_WR_PTR   = 0x04
REG_FIFO_OVF_CTR  = 0x05
REG_FIFO_RD_PTR   = 0x06
REG_FIFO_DATA      = 0x07
REG_FIFO_CONFIG    = 0x08
REG_MODE_CONFIG    = 0x09
REG_SPO2_CONFIG    = 0x0A
REG_LED1_PA        = 0x0C   # Red LED  — not used for egg detection
REG_LED2_PA        = 0x0D   # IR LED

# ---------------------------------------------------------------------------
# Tuning parameters
# ---------------------------------------------------------------------------
IR_LED_AMPLITUDE  = 0x1F    # 0x00=off … 0xFF=max; start low, increase if weak signal
SAMPLE_RATE       = 0x04    # 0x04 = 200 samples/sec  (bits [4:2] of SPO2_CONFIG)
PULSE_WIDTH       = 0x03    # 0x03 = 411 µs / 18-bit resolution (bits [1:0])
ADC_RANGE         = 0x20    # 0x20 = 4096 nA full scale (bits [6:5])
FIFO_AVG_SAMPLES  = 0x00    # no averaging — we want every raw sample
BASELINE_WINDOW   = 200     # number of samples for rolling baseline
PULSE_THRESHOLD   = 500     # IR must exceed baseline by this much to count as peak


def setup_sensor(bus: SMBus) -> None:
    """Reset and configure MAX30105 in Heart Rate mode (IR LED only)."""
    # Soft reset — clears all registers
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)

    # FIFO config: no sample averaging, FIFO rollover enabled
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10)

    # Heart Rate mode: IR LED only (0x02)
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x02)

    # SpO2 config: ADC range | sample rate | pulse width
    bus.write_byte_data(I2C_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE | PULSE_WIDTH)

    # IR LED amplitude only (Red LED left off)
    bus.write_byte_data(I2C_ADDRESS, REG_LED2_PA, IR_LED_AMPLITUDE)

    # Reset FIFO pointers so we start clean
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR, 0x00)


def get_num_samples_available(bus: SMBus) -> int:
    """Return how many unread samples are in the FIFO."""
    wr_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR)
    num = (wr_ptr - rd_ptr) % 32   # FIFO depth is 32 samples
    return num


def read_all_samples(bus: SMBus) -> list[int]:
    """Drain all available FIFO samples; return list of raw IR values."""
    num = get_num_samples_available(bus)
    if num == 0:
        return []

    # In Heart Rate mode each sample is 3 bytes (IR only)
    raw = bus.read_i2c_block_data(I2C_ADDRESS, REG_FIFO_DATA, num * 3)
    samples = []
    for i in range(num):
        offset = i * 3
        ir = (raw[offset] << 16 | raw[offset + 1] << 8 | raw[offset + 2]) & 0x3FFFF
        samples.append(ir)
    return samples


def check_fifo_overflow(bus: SMBus) -> bool:
    ovf = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR)
    if ovf > 0:
        print(f"  ⚠ FIFO overflow ({ovf} samples lost) — consider lowering sample rate")
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
        return True
    return False


def main() -> None:
    print("=" * 60)
    print("  MAX30105 Egg Heartbeat Test")
    print("=" * 60)
    print(f"  IR LED amplitude : 0x{IR_LED_AMPLITUDE:02X}")
    print(f"  Pulse threshold  : baseline + {PULSE_THRESHOLD}")
    print(f"  Baseline window  : {BASELINE_WINDOW} samples")
    print()

    baseline_buf: collections.deque[int] = collections.deque(maxlen=BASELINE_WINDOW)
    last_peak = False   # True while IR is above threshold (for edge detection)
    pulse_count = 0
    start_time = time.time()

    with SMBus(1) as bus:
        try:
            setup_sensor(bus)
        except OSError as e:
            print(f"ERROR: Could not communicate with MAX30105 at 0x{I2C_ADDRESS:02X}")
            print(f"  → {e}")
            print("  Check wiring and that I2C is enabled (sudo raspi-config)")
            return

        print("Sensor ready. Place egg (or finger) on sensor glass.")
        print("Press Ctrl+C to stop.\n")
        print(f"{'IR Raw':<12} {'Baseline':<12} {'Delta':<10} {'Pulse'}")
        print("-" * 50)

        try:
            while True:
                check_fifo_overflow(bus)
                samples = read_all_samples(bus)

                for ir in samples:
                    # Update rolling baseline with a slow-moving average
                    baseline_buf.append(ir)
                    baseline = int(sum(baseline_buf) / len(baseline_buf))
                    delta    = ir - baseline

                    # Detect rising edge above threshold (one pulse event per crossing)
                    is_peak = delta > PULSE_THRESHOLD
                    if is_peak and not last_peak:
                        pulse_count += 1
                        elapsed = time.time() - start_time
                        bpm_estimate = (pulse_count / elapsed) * 60 if elapsed > 5 else "—"
                        bpm_str = f"{bpm_estimate:.0f} BPM" if isinstance(bpm_estimate, float) else bpm_estimate
                        print(f"{ir:<12} {baseline:<12} {delta:<10} *** PULSE #{pulse_count}  ({bpm_str})")
                    else:
                        # Print every 20th sample to avoid flooding the terminal
                        if len(baseline_buf) % 20 == 0:
                            print(f"{ir:<12} {baseline:<12} {delta:<10}")

                    last_peak = is_peak

                time.sleep(0.02)   # 20 ms loop — fast enough to keep up with 200 sps

        except KeyboardInterrupt:
            elapsed = time.time() - start_time
            print("\n" + "=" * 50)
            print(f"  Stopped after {elapsed:.1f}s")
            print(f"  Total pulses detected : {pulse_count}")
            if elapsed > 5 and pulse_count > 0:
                print(f"  Estimated rate        : {(pulse_count / elapsed * 60):.1f} BPM")
            print("=" * 50)


if __name__ == "__main__":
    main()