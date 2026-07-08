"""
MAX30105 Finger BPM Monitor
----------------------------
Measures heart rate from a finger using the IR channel, with:
  - DC (baseline) removal so we isolate the pulsatile AC component
  - Light smoothing to reject per-sample ADC noise
  - An ADAPTIVE threshold based on the signal's own recent amplitude,
    instead of a fixed magic number — this is the main accuracy fix,
    since raw pulse amplitude varies a lot by finger, pressure, and LED power
  - A refractory period between beats, so a noisy/jittery signal near a
    real beat can't get counted as two beats (physiologically, hearts
    can't beat faster than ~220 BPM, so we ignore anything closer than that)
  - BPM computed from the average of the last several inter-beat intervals
    (IBI), not from "beats so far / total time elapsed" — IBI averaging
    responds correctly to rate changes and isn't dragged down by a slow
    start or a brief dropout
  - Basic finger-presence detection using the raw DC level, so it doesn't
    report a fake BPM when no finger is on the sensor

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

REG_FIFO_WR_PTR     = 0x04
REG_FIFO_OVF_CTR    = 0x05
REG_FIFO_RD_PTR     = 0x06
REG_FIFO_DATA       = 0x07
REG_FIFO_CONFIG     = 0x08
REG_MODE_CONFIG     = 0x09
REG_SPO2_CONFIG     = 0x0A
REG_LED1_PA         = 0x0C   # Red LED
REG_LED2_PA         = 0x0D   # IR LED
REG_MULTI_LED_CTRL1 = 0x11
REG_PART_ID         = 0xFF

# ---------------------------------------------------------------------------
# Sensor tuning
# ---------------------------------------------------------------------------
RED_LED_AMPLITUDE = 0x00    # off — not needed for BPM, IR alone is the standard channel
IR_LED_AMPLITUDE  = 0x40    # start conservative; raise if DC level sits too low with finger on
SAMPLE_RATE       = 0x00    # 0x00 = 50 samples/sec
PULSE_WIDTH       = 0x03    # 411 us / 18-bit resolution
ADC_RANGE         = 0x20    # 4096 nA full scale
FIFO_AVG_SAMPLES  = 0x00    # no hardware averaging
EFFECTIVE_SAMPLE_RATE_HZ = 50.0

# ---------------------------------------------------------------------------
# Pulse-detection tuning
# ---------------------------------------------------------------------------
DC_ALPHA          = 0.02   # slow EMA: tracks the baseline (DC) level to subtract out
AC_SMOOTH_ALPHA    = 0.3    # fast EMA: light smoothing of the AC signal to cut sample noise
ENVELOPE_DECAY     = 0.995  # per-sample decay of the running min/max envelope
THRESHOLD_RATIO    = 0.5    # fraction of envelope amplitude that counts as "risen enough"
MIN_AMPLITUDE      = 15     # ignore envelopes this small — treat as noise/no real pulse
MIN_BPM            = 40
MAX_BPM            = 220
MIN_IBI_SEC        = 60.0 / MAX_BPM
MAX_IBI_SEC        = 60.0 / MIN_BPM
IBI_HISTORY_LEN    = 6      # average BPM over the last N beats
FINGER_DC_THRESHOLD = 20000  # raw IR level below this = "no finger on sensor"; retune to your hardware


def setup_sensor(bus: SMBus) -> None:
    """Reset and configure MAX30105. IR only, Multi-LED mode."""
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)

    part_id = bus.read_byte_data(I2C_ADDRESS, REG_PART_ID)
    if part_id != 0x15:
        raise OSError(f"Unexpected part ID 0x{part_id:02X} (expected 0x15) — check wiring/address")

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x07)  # Multi-LED mode
    bus.write_byte_data(I2C_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE | PULSE_WIDTH)

    # Slot 1 = IR only. (Red left disabled — not used for BPM here.)
    bus.write_byte_data(I2C_ADDRESS, REG_MULTI_LED_CTRL1, 0x02)
    bus.write_byte_data(I2C_ADDRESS, REG_LED2_PA, IR_LED_AMPLITUDE)
    bus.write_byte_data(I2C_ADDRESS, REG_LED1_PA, RED_LED_AMPLITUDE)

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR, 0x00)
    time.sleep(0.1)


def get_num_samples_available(bus: SMBus) -> int:
    wr_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR)
    return (wr_ptr - rd_ptr) % 32


def read_all_samples(bus: SMBus) -> list[int]:
    """IR-only: 3 bytes per sample."""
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


def check_fifo_overflow(bus: SMBus) -> bool:
    ovf = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR)
    if ovf > 0:
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR,  0x00)
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR,  0x00)
        return True
    return False


class PulseDetector:
    """
    Tracks DC baseline, AC (pulsatile) component, an adaptive envelope,
    and beat timing with a refractory period. Call update(ir, t) once per
    sample; it returns True exactly on samples where a new beat is confirmed.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.dc = None
        self.ac_smooth = 0.0
        self.env_max = 0.0
        self.env_min = 0.0
        self.above_threshold = False
        self.last_beat_time = None
        self.ibi_history = collections.deque(maxlen=IBI_HISTORY_LEN)

    def finger_present(self, ir_raw: float) -> bool:
        return ir_raw > FINGER_DC_THRESHOLD

    def update(self, ir_raw: int, t: float) -> bool:
        if not self.finger_present(ir_raw):
            self.reset()
            return False

        if self.dc is None:
            self.dc = float(ir_raw)

        # Slow baseline tracks the DC level; subtracting it isolates the AC pulse
        self.dc += DC_ALPHA * (ir_raw - self.dc)
        raw_ac = ir_raw - self.dc

        # Light smoothing on the AC signal to reject single-sample ADC noise
        self.ac_smooth += AC_SMOOTH_ALPHA * (raw_ac - self.ac_smooth)

        # Envelope tracks recent peak/trough, decaying slowly so it can adapt
        # if the person's finger pressure or contact changes over time
        self.env_max = max(self.ac_smooth, self.env_max * ENVELOPE_DECAY)
        self.env_min = min(self.ac_smooth, self.env_min * ENVELOPE_DECAY)
        amplitude = self.env_max - self.env_min

        if amplitude < MIN_AMPLITUDE:
            # Signal too weak/flat to trust — likely poor contact, not a real pulse
            self.above_threshold = False
            return False

        threshold = self.env_min + amplitude * THRESHOLD_RATIO
        is_above = self.ac_smooth > threshold

        beat = False
        if is_above and not self.above_threshold:
            # Rising edge crossing the adaptive threshold = candidate beat
            if self.last_beat_time is None:
                self.last_beat_time = t
                beat = True
            else:
                ibi = t - self.last_beat_time
                if MIN_IBI_SEC <= ibi <= MAX_IBI_SEC:
                    self.ibi_history.append(ibi)
                    self.last_beat_time = t
                    beat = True
                elif ibi > MAX_IBI_SEC:
                    # Long gap (e.g. finger lifted briefly) — treat as a fresh start,
                    # don't let a stale long interval corrupt the average
                    self.last_beat_time = t
                # ibi < MIN_IBI_SEC: too soon after the last beat — refractory
                # period rejects this as noise, not a second real beat

        self.above_threshold = is_above
        return beat

    def bpm(self):
        if len(self.ibi_history) == 0:
            return None
        avg_ibi = sum(self.ibi_history) / len(self.ibi_history)
        return 60.0 / avg_ibi


def main() -> None:
    print("=" * 60)
    print("  MAX30105 Finger BPM Monitor")
    print("=" * 60)
    print(f"  IR LED amplitude   : 0x{IR_LED_AMPLITUDE:02X}")
    print(f"  Finger DC threshold: {FINGER_DC_THRESHOLD}")
    print(f"  Valid BPM range    : {MIN_BPM}-{MAX_BPM}")
    print()

    detector = PulseDetector()
    _last_print = [time.time()]

    with SMBus(1) as bus:
        try:
            setup_sensor(bus)
        except OSError as e:
            print(f"ERROR: Could not communicate with MAX30105 at 0x{I2C_ADDRESS:02X}")
            print(f"  -> {e}")
            print("  Check wiring and that I2C is enabled (sudo raspi-config)")
            return

        print("Sensor ready. Place your finger gently but fully on the sensor.")
        print("Hold still — motion is the #1 cause of bad readings.")
        print("Press Ctrl+C to stop.\n")

        try:
            while True:
                check_fifo_overflow(bus)
                samples = read_all_samples(bus)
                now = time.time()

                for ir in samples:
                    beat = detector.update(ir, now)

                    if not detector.finger_present(ir):
                        if now - _last_print[0] >= 1.0:
                            _last_print[0] = now
                            print("No finger detected...")
                        continue

                    if beat:
                        bpm = detector.bpm()
                        bpm_str = f"{bpm:.1f} BPM" if bpm else "(collecting...)"
                        print(f"IR={ir:<8} *** BEAT  ->  {bpm_str}")
                    elif now - _last_print[0] >= 1.0:
                        _last_print[0] = now
                        bpm = detector.bpm()
                        bpm_str = f"{bpm:.1f} BPM" if bpm else "(collecting...)"
                        print(f"IR={ir:<8} baseline={detector.dc:<10.1f} amp={(detector.env_max - detector.env_min):<6.1f} {bpm_str}")

                time.sleep(0.01)

        except KeyboardInterrupt:
            print("\nStopped.")
            bpm = detector.bpm()
            if bpm:
                print(f"Final BPM estimate: {bpm:.1f}")


if __name__ == "__main__":
    main()