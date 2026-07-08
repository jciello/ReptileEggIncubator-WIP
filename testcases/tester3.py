"""
MAX30105 Finger BPM Monitor (Red + IR)
----------------------------------------
Measures heart rate from a finger using BOTH LEDs:
  - IR drives beat detection (better tissue penetration, the standard
    channel used for pulse detection)
  - Red is read alongside as a second view through the finger tissue,
    for comparison / reference (and for SpO2-style ratio work later)

Detection approach:
  - DC (baseline) removal so we isolate the pulsatile AC component
  - Light smoothing to reject per-sample ADC noise
  - An ADAPTIVE threshold based on the signal's own recent amplitude,
    instead of a fixed magic number, since pulse amplitude varies a lot
    by finger, pressure, and LED power
  - HYSTERESIS: the signal must rise above a high threshold to arm a
    beat, then fall back below a separate, lower threshold before it can
    arm again. A single threshold lets a real pulse's dicrotic notch
    (a small secondary bump after the main beat) re-trigger detection,
    which silently doubles the BPM count — hysteresis is what stops that.
  - A refractory period between beats: both a hard floor (no faster than
    MAX_BPM) and an adaptive floor tied to the person's own recent beat
    spacing, so detection can't fire twice for one real heartbeat
  - BPM computed from the average of the last several inter-beat
    intervals (IBI), not "beats so far / total time elapsed"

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
RED_LED_AMPLITUDE = 0x40    # Red kept on, read alongside IR
IR_LED_AMPLITUDE  = 0x40    # start conservative; raise if DC level sits too low with finger on
SAMPLE_RATE       = 0x00    # 0x00 = 50 samples/sec
PULSE_WIDTH       = 0x03    # 411 us / 18-bit resolution
ADC_RANGE         = 0x20    # 4096 nA full scale
FIFO_AVG_SAMPLES  = 0x00    # no hardware averaging

# ---------------------------------------------------------------------------
# Pulse-detection tuning
# ---------------------------------------------------------------------------
DC_ALPHA           = 0.02   # slow EMA: tracks the baseline (DC) level to subtract out
AC_SMOOTH_ALPHA     = 0.2    # fast EMA: smooths the AC signal — lowered from a more aggressive
                              # value to further flatten the dicrotic notch relative to the
                              # main systolic peak, so it's less likely to reach threshold at all
ENVELOPE_DECAY      = 0.995  # per-sample decay of the running min/max envelope

THRESHOLD_RATIO_HIGH = 0.55  # fraction of envelope amplitude needed to ARM a beat (rising edge)
THRESHOLD_RATIO_LOW  = 0.30  # signal must fall back below this before it can arm again —
                              # this hysteresis gap is what stops the dicrotic notch (which
                              # usually doesn't dip this low) from being counted as a 2nd beat

MIN_AMPLITUDE       = 15     # ignore envelopes this small — treat as noise/no real pulse

MIN_BPM             = 40
MAX_BPM             = 180    # hard ceiling; a fixed 220 BPM was too permissive and let the
                              # notch through — 180 still comfortably covers real fingertip HR
MIN_IBI_SEC         = 60.0 / MAX_BPM   # hard floor, ~333 ms
MAX_IBI_SEC         = 60.0 / MIN_BPM

ADAPTIVE_REFRACTORY_FRACTION = 0.6  # ALSO reject any beat sooner than 60% of the recent average
                                     # IBI — this adapts the refractory window to the person's
                                     # actual heart rate rather than relying on one fixed floor,
                                     # since a fixed 333ms floor is too loose for someone at
                                     # 150+ BPM and unnecessarily tight for someone at 50 BPM

IBI_HISTORY_LEN     = 6      # average BPM over the last N beats
FINGER_DC_THRESHOLD = 20000  # raw IR level below this = "no finger on sensor"; retune to your hardware


def setup_sensor(bus: SMBus) -> None:
    """Reset and configure MAX30105 in Multi-LED mode with Red + IR both active."""
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)

    part_id = bus.read_byte_data(I2C_ADDRESS, REG_PART_ID)
    if part_id != 0x15:
        raise OSError(f"Unexpected part ID 0x{part_id:02X} (expected 0x15) — check wiring/address")

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x07)  # Multi-LED mode
    bus.write_byte_data(I2C_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE | PULSE_WIDTH)

    # Slot 1 = Red, Slot 2 = IR -> each FIFO sample is 6 bytes (3 Red + 3 IR)
    bus.write_byte_data(I2C_ADDRESS, REG_MULTI_LED_CTRL1, (0x02 << 4) | 0x01)
    bus.write_byte_data(I2C_ADDRESS, REG_LED1_PA, RED_LED_AMPLITUDE)
    bus.write_byte_data(I2C_ADDRESS, REG_LED2_PA, IR_LED_AMPLITUDE)

    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR, 0x00)
    time.sleep(0.1)


def get_num_samples_available(bus: SMBus) -> int:
    wr_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR)
    return (wr_ptr - rd_ptr) % 32


def read_all_samples(bus: SMBus) -> list[tuple[int, int]]:
    """Red + IR: 6 bytes per sample (3 Red + 3 IR)."""
    num = get_num_samples_available(bus)
    if num == 0:
        return []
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
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_WR_PTR,  0x00)
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
        bus.write_byte_data(I2C_ADDRESS, REG_FIFO_RD_PTR,  0x00)
        return True
    return False


class PulseDetector:
    """
    Tracks DC baseline, AC (pulsatile) component, an adaptive envelope,
    and beat timing using a hysteresis threshold plus a refractory period.
    Call update(ir, t) once per sample; it returns True exactly on samples
    where a new beat is confirmed.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.dc = None
        self.ac_smooth = 0.0
        self.env_max = 0.0
        self.env_min = 0.0
        self.armed = True          # True = ready to detect the next rising edge
        self.last_beat_time = None
        self.ibi_history = collections.deque(maxlen=IBI_HISTORY_LEN)

    def finger_present(self, ir_raw: float) -> bool:
        return ir_raw > FINGER_DC_THRESHOLD

    def _min_interval(self) -> float:
        """Hard floor, tightened further by an adaptive floor once we know the person's rate."""
        if not self.ibi_history:
            return MIN_IBI_SEC
        avg_ibi = sum(self.ibi_history) / len(self.ibi_history)
        return max(MIN_IBI_SEC, avg_ibi * ADAPTIVE_REFRACTORY_FRACTION)

    def update(self, ir_raw: int, t: float) -> bool:
        if not self.finger_present(ir_raw):
            self.reset()
            return False

        if self.dc is None:
            self.dc = float(ir_raw)

        # Slow baseline isolates the AC (pulsatile) component
        self.dc += DC_ALPHA * (ir_raw - self.dc)
        raw_ac = ir_raw - self.dc

        # Light smoothing rejects single-sample noise and blunts the notch
        self.ac_smooth += AC_SMOOTH_ALPHA * (raw_ac - self.ac_smooth)

        # Adaptive envelope so the threshold tracks the signal's real amplitude
        self.env_max = max(self.ac_smooth, self.env_max * ENVELOPE_DECAY)
        self.env_min = min(self.ac_smooth, self.env_min * ENVELOPE_DECAY)
        amplitude = self.env_max - self.env_min

        if amplitude < MIN_AMPLITUDE:
            return False

        high_thresh = self.env_min + amplitude * THRESHOLD_RATIO_HIGH
        low_thresh  = self.env_min + amplitude * THRESHOLD_RATIO_LOW

        # Hysteresis re-arm: once we've fired, we don't accept a new beat until
        # the signal actually falls back below the low threshold. This is what
        # blocks the dicrotic notch — a real notch wobble typically doesn't dip
        # that far back down, so it can't re-arm detection on its own.
        if not self.armed:
            if self.ac_smooth < low_thresh:
                self.armed = True
            return False

        if self.ac_smooth <= high_thresh:
            return False

        # Signal just crossed the high threshold while armed -> candidate beat
        self.armed = False

        if self.last_beat_time is None:
            self.last_beat_time = t
            return True

        ibi = t - self.last_beat_time
        if ibi < self._min_interval():
            # Too soon to be a real second beat — refractory rejection.
            # Don't update last_beat_time; treat as noise on top of the real beat.
            return False

        if ibi <= MAX_IBI_SEC:
            self.ibi_history.append(ibi)
        # else: unusually long gap (e.g. brief contact loss) — accept the beat
        # timing but don't let the stale interval distort the IBI average

        self.last_beat_time = t
        return True

    def bpm(self):
        if len(self.ibi_history) == 0:
            return None
        avg_ibi = sum(self.ibi_history) / len(self.ibi_history)
        return 60.0 / avg_ibi


def main() -> None:
    print("=" * 60)
    print("  MAX30105 Finger BPM Monitor (Red + IR)")
    print("=" * 60)
    print(f"  Red LED amplitude  : 0x{RED_LED_AMPLITUDE:02X}")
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

                for red, ir in samples:
                    beat = detector.update(ir, now)

                    if not detector.finger_present(ir):
                        if now - _last_print[0] >= 1.0:
                            _last_print[0] = now
                            print("No finger detected...")
                        continue

                    if beat:
                        bpm = detector.bpm()
                        bpm_str = f"{bpm:.1f} BPM" if bpm else "(collecting...)"
                        print(f"Red={red:<8} IR={ir:<8} *** BEAT  ->  {bpm_str}")
                    elif now - _last_print[0] >= 1.0:
                        _last_print[0] = now
                        bpm = detector.bpm()
                        bpm_str = f"{bpm:.1f} BPM" if bpm else "(collecting...)"
                        amp = detector.env_max - detector.env_min
                        print(f"Red={red:<8} IR={ir:<8} baseline={detector.dc:<10.1f} amp={amp:<6.1f} {bpm_str}")

                time.sleep(0.01)

        except KeyboardInterrupt:
            print("\nStopped.")
            bpm = detector.bpm()
            if bpm:
                print(f"Final BPM estimate: {bpm:.1f}")


if __name__ == "__main__":
    main()