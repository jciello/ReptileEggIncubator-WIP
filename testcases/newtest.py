"""
MAX30105 x3 Finger BPM Monitor (via PCA9548A I2C multiplexer)
----------------------------------------------------------------
Reads three MAX30105 sensors on one I2C bus using a PCA9548A multiplexer,
since all three sensors share the same fixed I2C address (0x57) and can't
otherwise coexist on the bus.

Each sensor:
  - Uses Red + IR (Multi-LED mode); IR drives beat detection, Red is read
    alongside for reference
  - Has its own independent PulseDetector — baseline, envelope, and beat
    history are per-sensor and never shared

Wiring:
  Pi 3.3V (pin 1)  -> PCA9548A VIN  -> also direct to all 3 MAX30105 VIN
  Pi GND   (pin 6) -> PCA9548A GND  -> also direct to all 3 MAX30105 GND
  Pi SDA   (pin 3) -> PCA9548A SDA
  Pi SCL   (pin 5) -> PCA9548A SCL
  PCA9548A A0/A1/A2 -> GND (sets mux address to 0x70)
  PCA9548A SD0/SC0  -> MAX30105 #1 SDA/SCL  (mux channel 0)
  PCA9548A SD1/SC1  -> MAX30105 #2 SDA/SCL  (mux channel 1)
  PCA9548A SD2/SC2  -> MAX30105 #3 SDA/SCL  (mux channel 2)

IMPORTANT: only SDA/SCL run through the mux. VIN/GND go straight from the
Pi (or a 3.3V rail) to all three sensor boards in parallel.

Enable I2C first:  sudo raspi-config -> Interface Options -> I2C -> Yes
Install deps:      pip install smbus2

----------------------------------------------------------------
CHANGES vs. original version (why beats weren't detecting reliably):

1. TIMESTAMP BUG (fixed): the old code stamped every sample pulled out of
   a single FIFO read with the same time.time() value. Since the loop
   polls every ~10ms but the sensor only produces a new sample every 20ms
   (50 sps), a poll often returns 2+ samples at once — and those were all
   getting the same timestamp, corrupting inter-beat-interval math and
   silently killing/garbling beat detection. Fixed by reconstructing each
   sample's timestamp from the known fixed sample period instead of the
   wall clock.

2. CALIBRATION MODE (added): MIN_AMPLITUDE and FINGER_DC_THRESHOLD were
   guesses in the original code. Real values depend on your exact LED
   current, finger, and skin tone. Run with `--calibrate` to print the
   live DC level, AC amplitude, and threshold for each sensor so you can
   set these constants correctly for your hardware instead of guessing.
"""

import sys
import time
import collections
from smbus2 import SMBus

# ---------------------------------------------------------------------------
# I2C addresses
# ---------------------------------------------------------------------------
PCA9548A_ADDRESS = 0x70   # default with A0/A1/A2 tied to GND
MAX30105_ADDRESS = 0x57   # fixed address, same on every board

MUX_CHANNELS = (0, 1, 2)  # which PCA9548A channels have a sensor attached

# ---------------------------------------------------------------------------
# MAX30105 register map
# ---------------------------------------------------------------------------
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
RED_LED_AMPLITUDE = 0x40
IR_LED_AMPLITUDE  = 0x40
SAMPLE_RATE       = 0x00    # 50 samples/sec
PULSE_WIDTH       = 0x03    # 411 us / 18-bit resolution
ADC_RANGE         = 0x20    # 4096 nA full scale
FIFO_AVG_SAMPLES  = 0x00    # no hardware averaging

# Must match SAMPLE_RATE above. 0x00 = 50 sps -> 0.02s/sample.
# If you change SAMPLE_RATE, update this too — it's used to reconstruct
# accurate per-sample timestamps (see CHANGES note above).
SAMPLE_PERIOD_SEC = 1.0 / 50.0

# ---------------------------------------------------------------------------
# Pulse-detection tuning
# ---------------------------------------------------------------------------
DC_ALPHA          = 0.02
AC_SMOOTH_ALPHA    = 0.3
ENVELOPE_DECAY     = 0.995
THRESHOLD_RATIO    = 0.5
MIN_AMPLITUDE      = 15      # <-- likely needs retuning; run --calibrate
MIN_BPM            = 40
MAX_BPM            = 220
MIN_IBI_SEC        = 60.0 / MAX_BPM
MAX_IBI_SEC        = 60.0 / MIN_BPM
IBI_HISTORY_LEN    = 6
FINGER_DC_THRESHOLD = 20000  # <-- likely needs retuning; run --calibrate


def select_mux_channel(bus: SMBus, channel: int) -> None:
    """Switch the PCA9548A so only `channel` is connected to the master bus."""
    if not 0 <= channel <= 7:
        raise ValueError("channel must be 0-7")
    bus.write_byte(PCA9548A_ADDRESS, 1 << channel)
    time.sleep(0.001)  # brief settle time; some mux boards need this before the
                        # next transaction is reliable, especially right after boot


def setup_sensor(bus: SMBus) -> None:
    """Reset and configure a MAX30105 in Multi-LED mode with Red + IR both active.
    Caller must have already selected the correct mux channel."""
    bus.write_byte_data(MAX30105_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)

    part_id = bus.read_byte_data(MAX30105_ADDRESS, REG_PART_ID)
    if part_id != 0x15:
        raise OSError(f"Unexpected part ID 0x{part_id:02X} (expected 0x15) — check wiring/address")

    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)
    bus.write_byte_data(MAX30105_ADDRESS, REG_MODE_CONFIG, 0x07)  # Multi-LED mode
    bus.write_byte_data(MAX30105_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE | PULSE_WIDTH)

    # Slot 1 = Red, Slot 2 = IR -> each FIFO sample is 6 bytes (3 Red + 3 IR)
    bus.write_byte_data(MAX30105_ADDRESS, REG_MULTI_LED_CTRL1, (0x02 << 4) | 0x01)
    bus.write_byte_data(MAX30105_ADDRESS, REG_LED1_PA, RED_LED_AMPLITUDE)
    bus.write_byte_data(MAX30105_ADDRESS, REG_LED2_PA, IR_LED_AMPLITUDE)

    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR, 0x00)
    time.sleep(0.1)


def get_num_samples_available(bus: SMBus) -> int:
    wr_ptr = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR)
    return (wr_ptr - rd_ptr) % 32


def read_all_samples(bus: SMBus) -> list[tuple[int, int]]:
    """Red + IR: 6 bytes per sample. Caller must have already selected the mux channel."""
    num = get_num_samples_available(bus)
    if num == 0:
        return []
    raw = bus.read_i2c_block_data(MAX30105_ADDRESS, REG_FIFO_DATA, num * 6)
    samples = []
    for i in range(num):
        offset = i * 6
        red = (raw[offset] << 16 | raw[offset + 1] << 8 | raw[offset + 2]) & 0x3FFFF
        ir  = (raw[offset + 3] << 16 | raw[offset + 4] << 8 | raw[offset + 5]) & 0x3FFFF
        samples.append((red, ir))
    return samples


def check_fifo_overflow(bus: SMBus) -> bool:
    ovf = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_OVF_CTR)
    if ovf > 0:
        bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR,  0x00)
        bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
        bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR,  0x00)
        return True
    return False


class PulseDetector:
    """
    Per-sensor pulse detector. Tracks DC baseline, AC (pulsatile) component,
    an adaptive envelope, and beat timing with a refractory period.
    Call update(ir, t) once per sample; returns True on a confirmed beat.
    `t` must be a monotonically increasing, accurately-spaced timestamp in
    seconds — do NOT pass the same wall-clock value for multiple samples
    pulled from one FIFO read (see reconstruct_sample_times below).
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
        # last computed amplitude/threshold, exposed for --calibrate mode
        self.last_amplitude = 0.0
        self.last_threshold = 0.0

    def finger_present(self, ir_raw: float) -> bool:
        return ir_raw > FINGER_DC_THRESHOLD

    def update(self, ir_raw: int, t: float) -> bool:
        if not self.finger_present(ir_raw):
            self.reset()
            return False

        if self.dc is None:
            self.dc = float(ir_raw)

        self.dc += DC_ALPHA * (ir_raw - self.dc)
        raw_ac = ir_raw - self.dc
        self.ac_smooth += AC_SMOOTH_ALPHA * (raw_ac - self.ac_smooth)

        self.env_max = max(self.ac_smooth, self.env_max * ENVELOPE_DECAY)
        self.env_min = min(self.ac_smooth, self.env_min * ENVELOPE_DECAY)
        amplitude = self.env_max - self.env_min
        self.last_amplitude = amplitude

        if amplitude < MIN_AMPLITUDE:
            self.above_threshold = False
            self.last_threshold = self.env_min
            return False

        threshold = self.env_min + amplitude * THRESHOLD_RATIO
        self.last_threshold = threshold
        is_above = self.ac_smooth > threshold

        beat = False
        if is_above and not self.above_threshold:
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
                    self.last_beat_time = t
                # ibi < MIN_IBI_SEC: refractory period, reject as noise

        self.above_threshold = is_above
        return beat

    def bpm(self):
        if len(self.ibi_history) == 0:
            return None
        avg_ibi = sum(self.ibi_history) / len(self.ibi_history)
        return 60.0 / avg_ibi


class Max30105Channel:
    """Wraps one physical MAX30105 sitting behind a given PCA9548A channel.
    Every bus transaction to this sensor is preceded by a mux select, since
    all three sensors share the same I2C address and would otherwise collide."""

    def __init__(self, bus: SMBus, mux_channel: int, label: str):
        self.bus = bus
        self.mux_channel = mux_channel
        self.label = label
        self.detector = PulseDetector()

    def _select(self) -> None:
        select_mux_channel(self.bus, self.mux_channel)

    def setup(self) -> None:
        self._select()
        setup_sensor(self.bus)

    def poll(self) -> list[tuple[int, int]]:
        self._select()
        check_fifo_overflow(self.bus)
        return read_all_samples(self.bus)


def reconstruct_sample_times(now: float, num_samples: int) -> list[float]:
    """
    A single poll() can return several buffered samples at once (the poll
    loop runs faster than the 20ms sample period, or I2C/mux overhead adds
    jitter). Stamping all of them with `now` collapses the time between
    them to zero and corrupts inter-beat-interval math. Instead, treat the
    most recent sample as occurring at `now` and step earlier samples back
    by the known fixed sample period.
    """
    return [now - (num_samples - 1 - i) * SAMPLE_PERIOD_SEC for i in range(num_samples)]


def main() -> None:
    calibrate = "--calibrate" in sys.argv

    print("=" * 70)
    print("  MAX30105 x3 Finger BPM Monitor (PCA9548A multiplexed)")
    print("=" * 70)
    print(f"  Mux address        : 0x{PCA9548A_ADDRESS:02X}")
    print(f"  Sensor channels     : {MUX_CHANNELS}")
    print(f"  Red / IR amplitude  : 0x{RED_LED_AMPLITUDE:02X} / 0x{IR_LED_AMPLITUDE:02X}")
    print(f"  Finger DC threshold : {FINGER_DC_THRESHOLD}")
    print(f"  Min beat amplitude  : {MIN_AMPLITUDE}")
    print(f"  Valid BPM range     : {MIN_BPM}-{MAX_BPM}")
    if calibrate:
        print("\n  ** CALIBRATION MODE **")
        print("  Place a finger on each sensor and watch the numbers below.")
        print("  - 'dc' should sit comfortably above FINGER_DC_THRESHOLD once a")
        print("    finger is on (and not pinned at/near the ADC max ~262143,")
        print("    which means the LED is saturating — lower LED amplitude).")
        print("  - 'amp' (AC amplitude) should be comfortably above")
        print("    MIN_AMPLITUDE while a finger is on. If it hovers below or")
        print("    just around MIN_AMPLITUDE, either lower MIN_AMPLITUDE to")
        print("    ~50-70% of the typical steady value you see here, or raise")
        print("    RED_LED_AMPLITUDE/IR_LED_AMPLITUDE for more signal.")
        print("  - 'beat' flags show when a beat was registered.")
    print()

    with SMBus(1) as bus:
        sensors = [
            Max30105Channel(bus, ch, label=f"Sensor {i+1} (ch{ch})")
            for i, ch in enumerate(MUX_CHANNELS)
        ]

        for s in sensors:
            try:
                s.setup()
                print(f"{s.label}: initialized OK")
            except OSError as e:
                print(f"{s.label}: ERROR — {e}")
                print("  Check wiring for this channel and that I2C is enabled.")
                return

        print("\nAll sensors ready. Place a finger on each sensor.")
        print("Press Ctrl+C to stop.\n")

        _last_print = [time.time()]
        print_interval = 0.2 if calibrate else 1.0

        try:
            while True:
                now = time.time()
                lines = []

                for s in sensors:
                    try:
                        samples = s.poll()
                    except OSError as e:
                        lines.append(f"  {s.label:<16} I2C error: {e} (skipping this cycle)")
                        continue

                    latest_ir = None
                    latest_red = None
                    beat_this_cycle = False

                    sample_times = reconstruct_sample_times(now, len(samples))
                    for (red, ir), t in zip(samples, sample_times):
                        beat = s.detector.update(ir, t)
                        latest_ir, latest_red = ir, red
                        beat_this_cycle = beat_this_cycle or beat

                    if latest_ir is None:
                        lines.append(f"  {s.label:<16} no new samples")
                        continue

                    if not s.detector.finger_present(latest_ir):
                        lines.append(f"  {s.label:<16} no finger detected  (dc~{latest_ir})")
                        continue

                    if calibrate:
                        d = s.detector
                        marker = " *** BEAT" if beat_this_cycle else ""
                        lines.append(
                            f"  {s.label:<16} dc={d.dc:8.0f}  ac={d.ac_smooth:8.1f}  "
                            f"amp={d.last_amplitude:7.1f}  thr={d.last_threshold:7.1f}"
                            f"{marker}"
                        )
                        continue

                    bpm = s.detector.bpm()
                    bpm_str = f"{bpm:.1f} BPM" if bpm else "(collecting...)"
                    marker = " *** BEAT" if beat_this_cycle else ""
                    lines.append(
                        f"  {s.label:<16} Red={latest_red:<8} IR={latest_ir:<8} {bpm_str}{marker}"
                    )

                if now - _last_print[0] >= print_interval:
                    _last_print[0] = now
                    print("-" * 70)
                    for line in lines:
                        print(line)

                time.sleep(0.01)

        except KeyboardInterrupt:
            print("\nStopped.")
            for s in sensors:
                bpm = s.detector.bpm()
                if bpm:
                    print(f"{s.label}: final BPM estimate {bpm:.1f}")


if __name__ == "__main__":
    main()