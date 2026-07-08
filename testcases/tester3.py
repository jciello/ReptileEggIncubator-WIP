"""
MAX30105 Egg Heartbeat / Pulse Test Script
------------------------------------------
Uses BOTH Red and IR LEDs to detect embryo movement / heartbeat through the
egg shell. Prints raw values for each channel, a slow-tracking baseline per
channel, and flags when a pulse peak is detected above the threshold (IR
channel drives the pulse-detection logic; Red is shown alongside for
comparison/reference).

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

REG_INTR_STATUS_1   = 0x00
REG_INTR_ENABLE_1    = 0x02
REG_FIFO_WR_PTR      = 0x04
REG_FIFO_OVF_CTR     = 0x05
REG_FIFO_RD_PTR      = 0x06
REG_FIFO_DATA        = 0x07
REG_FIFO_CONFIG      = 0x08
REG_MODE_CONFIG      = 0x09
REG_SPO2_CONFIG      = 0x0A
REG_LED1_PA          = 0x0C   # Red LED
REG_LED2_PA          = 0x0D   # IR LED
REG_MULTI_LED_CTRL1  = 0x11   # Chooses which LED populates FIFO slot 1 & 2
REG_PART_ID          = 0xFF

# ---------------------------------------------------------------------------
# Tuning parameters
# ---------------------------------------------------------------------------
RED_LED_AMPLITUDE = 0x50    # 0x00=off … 0xFF=max
IR_LED_AMPLITUDE  = 0x50    # 0x00=off … 0xFF=max; retune based on saturation headroom
SAMPLE_RATE       = 0x00    # 0x00 = 50 samples/sec (slowest setting)
PULSE_WIDTH       = 0x03    # 0x03 = 411 µs / 18-bit resolution (bits [1:0])
ADC_RANGE         = 0x20    # 0x20 = 4096 nA full scale (bits [6:5])
FIFO_AVG_SAMPLES  = 0x00    # no hardware averaging — we want every raw sample
BASELINE_ALPHA    = 0.02    # slow EMA smoothing factor (lower = slower baseline)
PULSE_THRESHOLD   = 50      # delta above baseline (IR channel) that counts as a pulse; retune empirically


def setup_sensor(bus: SMBus) -> None:
    """Reset and configure MAX30105 in Multi-LED mode with Red + IR both active."""
    # Soft reset — clears all registers
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)

    # Sanity check: confirm we're actually talking to a MAX30105/30102
    part_id = bus.read_byte_data(I2C_ADDRESS, REG_PART_ID)
    if part_id != 0x15:
        raise OSError(f"Unexpected part ID 0x{part_id:02X} (expected 0x15) — check wiring/address")

    # FIFO config: no averaging, FIFO rollover enabled, almost-full at 17
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)

    # Multi-LED mode (0x07) lets us choose which LED populates each FIFO slot.
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x07)

    # SpO2 config: ADC range | sample rate | pulse width
    bus.write_byte_data(I2C_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE | PULSE_WIDTH)

    # Slot 1 = Red LED, Slot 2 = IR LED → each FIFO sample is 6 bytes (3 Red + 3 IR)
    # MULTI_LED_CTRL1 bits [2:0] = slot 1, bits [6:4] = slot 2
    # LED codes: 0x01 = Red, 0x02 = IR
    bus.write_byte_data(I2C_ADDRESS, REG_MULTI_LED_CTRL1, (0x02 << 4) | 0x01)

    # Power both LEDs
    bus.write_byte_data(I2C_ADDRESS, REG_LED1_PA, RED_LED_AMPLITUDE)
    bus.write_byte_data(I2C_ADDRESS, REG_LED2_PA, IR_LED_AMPLITUDE)

    # Reset FIFO pointers so we start clean
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR, 0x00)
    time.sleep(0.1)  # let FIFO stabilise after reset


def get_num_samples_available(bus: SMBus) -> int:
    """Return how many unread samples are in the FIFO."""
    wr_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR)
    return (wr_ptr - rd_ptr) % 32   # FIFO depth is 32 samples


def read_all_samples(bus: SMBus) -> list[tuple[int, int]]:
    """Drain all available FIFO samples; return list of (red, ir) tuples."""
    num = get_num_samples_available(bus)
    if num == 0:
        return []

    # With both slots active, each sample is 6 bytes: 3 Red + 3 IR
    raw = bus.read_i2c_block_data(I2C_ADDRESS, REG_FIFO_DATA, num * 6)
    samples = []
    for i in range(num):
        offset = i * 6
        red = (raw[offset] << 16 | raw[offset + 1] << 8 | raw[offset + 2]) & 0x3FFFF
        ir  = (raw[offset + 3] << 16 | raw[offset + 4] << 8 | raw[offset + 5]) & 0x3FFFF
        samples.append((red, ir))
    return samples


def check_fifo_overflow(bus: SMBus) -> bool:
    ovf = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR)
    if ovf > 0:
        # Hard reset FIFO pointers to recover cleanly
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR,  0x00)
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR,  0x00)
        return True
    return False


def main() -> None:
    print("=" * 60)
    print("  MAX30105 Egg Heartbeat Test (Red + IR)")
    print("=" * 60)
    print(f"  Red LED amplitude : 0x{RED_LED_AMPLITUDE:02X}")
    print(f"  IR LED amplitude  : 0x{IR_LED_AMPLITUDE:02X}")
    print(f"  Pulse threshold   : baseline(IR) + {PULSE_THRESHOLD}")
    print(f"  Baseline EMA a    : {BASELINE_ALPHA}")
    print()

    red_baseline = None   # slow EMA for Red channel (display only)
    ir_baseline = None    # slow EMA for IR channel (drives pulse detection)
    last_peak = False     # True while IR is above threshold (for edge detection)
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
        print(f"{'Red Raw':<10} {'IR Raw':<10} {'IR Base':<10} {'IR Delta':<10} {'Pulse'}")
        print("-" * 60)
        _last_print = [time.time()]  # mutable so inner scope can update it

        try:
            while True:
                check_fifo_overflow(bus)
                samples = read_all_samples(bus)

                for red, ir in samples:
                    if ir_baseline is None:
                        red_baseline = float(red)
                        ir_baseline = float(ir)

                    # Delta uses the baseline BEFORE updating it with this sample,
                    # so a real pulse doesn't get partially absorbed into its own baseline.
                    ir_delta = ir - ir_baseline
                    ir_baseline += BASELINE_ALPHA * (ir - ir_baseline)
                    red_baseline += BASELINE_ALPHA * (red - red_baseline)

                    # Detect rising edge above threshold on IR channel
                    is_peak = ir_delta > PULSE_THRESHOLD
                    if is_peak and not last_peak:
                        pulse_count += 1
                        elapsed = time.time() - start_time
                        bpm_estimate = (pulse_count / elapsed) * 60 if elapsed > 5 else "—"
                        bpm_str = f"{bpm_estimate:.0f} BPM" if isinstance(bpm_estimate, float) else bpm_estimate
                        print(f"{red:<10} {ir:<10} {ir_baseline:<10.1f} {ir_delta:<10.1f} *** PULSE #{pulse_count}  ({bpm_str})")
                    else:
                        # Print once per second to keep output readable
                        now_t = time.time()
                        if now_t - _last_print[0] >= 1.0:
                            _last_print[0] = now_t
                            print(f"{red:<10} {ir:<10} {ir_baseline:<10.1f} {ir_delta:<10.1f}")

                    last_peak = is_peak

                time.sleep(0.01)   # 10 ms loop — drain FIFO before it fills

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