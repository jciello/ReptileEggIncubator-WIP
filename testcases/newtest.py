import time
import collections
import statistics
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
REG_MULTI_LED_CTRL1 = 0x11   # Slot2 (bits 6:4) | Slot1 (bits 2:0)
REG_PART_ID         = 0xFF

# Multi-LED slot codes (SPO2_CONFIG multi-LED mode)
SLOT_RED = 0x01
SLOT_IR  = 0x02

# ---------------------------------------------------------------------------
# Sensor tuning
# ---------------------------------------------------------------------------
SAMPLE_RATE_REG    = 0x00    # 50 samples/sec (see SPO2_CONFIG SR bits)
SAMPLE_RATE_SPS    = 50
SAMPLE_PERIOD_SEC  = 1.0 / SAMPLE_RATE_SPS
PULSE_WIDTH        = 0x03    # 411 us / 18-bit resolution
ADC_RANGE          = 0x20    # 4096 nA full scale
FIFO_AVG_SAMPLES   = 0x00    # no hardware averaging

RED_LED_AMPLITUDE_DEFAULT = 0x1F
IR_LED_AMPLITUDE_DEFAULT  = 0x1F
LED_AMPLITUDE_MIN         = 0x04
LED_AMPLITUDE_MAX         = 0xFF

# ---- LED auto-gain control (AGC) ----
AGC_TARGET_DC     = 100000   # target IR DC operating point (18-bit ADC, full scale 262143)
AGC_DC_DEADBAND   = 15000
AGC_STEP          = 4
AGC_INTERVAL_SEC  = 1.0

# ---------------------------------------------------------------------------
# Pulse-detection tuning
# ---------------------------------------------------------------------------
DC_ALPHA            = 0.02   # baseline (DC) tracker — slow, removes wander
LP1_ALPHA           = 0.35   # 1st-stage low-pass on the AC component
LP2_ALPHA           = 0.35   # 2nd-stage low-pass (cascade -> steeper rolloff)
ENVELOPE_DECAY      = 0.995
THRESHOLD_RATIO     = 0.5
MIN_AMPLITUDE       = 12
MIN_BPM             = 40
MAX_BPM             = 220
MIN_IBI_SEC         = 60.0 / MAX_BPM
MAX_IBI_SEC         = 60.0 / MIN_BPM
IBI_HISTORY_LEN     = 8
IBI_OUTLIER_FRAC    = 0.30   # reject a beat if its IBI differs from the
                              # running median by more than this fraction
MIN_BEATS_FOR_BPM   = 3
FINGER_DC_THRESHOLD = 20000  # retune to your hardware
MIN_PERFUSION_INDEX = 0.05   # AC-amplitude / DC (%) — below this, signal
                              # is too weak to trust a BPM number from


def select_mux_channel(bus: SMBus, channel: int) -> None:
    """Switch the PCA9548A so only `channel` is connected to the master bus."""
    if not 0 <= channel <= 7:
        raise ValueError("channel must be 0-7")
    bus.write_byte(PCA9548A_ADDRESS, 1 << channel)
    time.sleep(0.001)


def setup_sensor(bus: SMBus, red_amp: int = RED_LED_AMPLITUDE_DEFAULT,
                 ir_amp: int = IR_LED_AMPLITUDE_DEFAULT) -> None:
    """Reset and configure a MAX30105 in Multi-LED mode with Red + IR both active."""
    bus.write_byte_data(MAX30105_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)

    part_id = bus.read_byte_data(MAX30105_ADDRESS, REG_PART_ID)
    if part_id != 0x15:
        raise OSError(f"Unexpected part ID 0x{part_id:02X} (expected 0x15) — check wiring/address")

    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)
    bus.write_byte_data(MAX30105_ADDRESS, REG_MODE_CONFIG, 0x07)  # Multi-LED mode
    bus.write_byte_data(MAX30105_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE_REG | PULSE_WIDTH)

    bus.write_byte_data(MAX30105_ADDRESS, REG_MULTI_LED_CTRL1, (SLOT_IR << 4) | SLOT_RED)
    bus.write_byte_data(MAX30105_ADDRESS, REG_LED1_PA, red_amp)
    bus.write_byte_data(MAX30105_ADDRESS, REG_LED2_PA, ir_amp)

    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR, 0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR, 0x00)
    time.sleep(0.1)


def get_num_samples_available(bus: SMBus) -> int:
    wr_ptr = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR)
    rd_ptr = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR)
    return (wr_ptr - rd_ptr) % 32


def read_all_samples(bus: SMBus) -> list[tuple[int, int]]:
    """Red + IR: 6 bytes per sample.
    Optimized to read in max 30-byte chunks to prevent timing lag."""
    num = get_num_samples_available(bus)
    if num == 0:
        return []
    
    samples = []
    bytes_per_sample = 6
    max_samples_per_chunk = 5  # 5 * 6 = 30 bytes (Safely under 32-byte limit)
    
    samples_read = 0
    while samples_read < num:
        to_read = min(max_samples_per_chunk, num - samples_read)
        try:
            raw = bus.read_i2c_block_data(MAX30105_ADDRESS, REG_FIFO_DATA, to_read * bytes_per_sample)
            for i in range(to_read):
                offset = i * bytes_per_sample
                red = (raw[offset] << 16 | raw[offset + 1] << 8 | raw[offset + 2]) & 0x3FFFF
                ir  = (raw[offset + 3] << 16 | raw[offset + 4] << 8 | raw[offset + 5]) & 0x3FFFF
                samples.append((red, ir))
            samples_read += to_read
        except OSError:
            break
            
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
    def __init__(self):
        self.reset()

    def reset(self):
        self.dc = None
        self.lp1 = 0.0
        self.lp2 = 0.0
        self.prev_filtered = 0.0
        self.rising = False
        self.peak_value = float("-inf")
        self.peak_time = None
        self.env_max = 0.0
        self.env_min = 0.0
        self.last_beat_time = None
        self.ibi_history = collections.deque(maxlen=IBI_HISTORY_LEN)
        self.last_perfusion_index = 0.0

    def finger_present(self, ir_raw: float) -> bool:
        return ir_raw > FINGER_DC_THRESHOLD

    def update(self, ir_raw: int, t: float) -> bool:
        if not self.finger_present(ir_raw):
            self.reset()
            return False

        if self.dc is None:
            self.dc = float(ir_raw)
            self.lp1 = 0.0
            self.lp2 = 0.0

        self.dc += DC_ALPHA * (ir_raw - self.dc)
        raw_ac = ir_raw - self.dc

        self.lp1 += LP1_ALPHA * (raw_ac - self.lp1)
        self.lp2 += LP2_ALPHA * (self.lp1 - self.lp2)
        filtered = self.lp2

        self.env_max = max(filtered, self.env_max * ENVELOPE_DECAY)
        self.env_min = min(filtered, self.env_min * ENVELOPE_DECAY)
        amplitude = self.env_max - self.env_min

        if self.dc:
            self.last_perfusion_index = (amplitude / self.dc) * 100.0

        beat = False

        if amplitude >= MIN_AMPLITUDE:
            threshold = self.env_min + amplitude * THRESHOLD_RATIO
            slope = filtered - self.prev_filtered

            if slope > 0:
                self.rising = True
                if filtered > self.peak_value:
                    self.peak_value = filtered
                    self.peak_time = t
            elif self.rising:
                self.rising = False
                if self.peak_value > threshold:
                    beat = self._confirm_beat(self.peak_time)
                self.peak_value = float("-inf")

        self.prev_filtered = filtered
        return beat

    def _confirm_beat(self, t: float) -> bool:
        if self.last_beat_time is None:
            self.last_beat_time = t
            return True

        ibi = t - self.last_beat_time
        if ibi < MIN_IBI_SEC:
            return False
        if ibi > MAX_IBI_SEC:
            self.last_beat_time = t
            return True

        if self.ibi_history:
            median_ibi = statistics.median(self.ibi_history)
            if abs(ibi - median_ibi) > IBI_OUTLIER_FRAC * median_ibi:
                self.last_beat_time = t
                return True

        self.ibi_history.append(ibi)
        self.last_beat_time = t
        return True

    def bpm(self):
        if len(self.ibi_history) < MIN_BEATS_FOR_BPM:
            return None
        med_ibi = statistics.median(self.ibi_history)
        return 60.0 / med_ibi

    def signal_quality_ok(self) -> bool:
        return self.last_perfusion_index >= MIN_PERFUSION_INDEX


class Max30105Channel:
    def __init__(self, bus: SMBus, mux_channel: int, label: str):
        self.bus = bus
        self.mux_channel = mux_channel
        self.label = label
        self.detector = PulseDetector()
        self.red_amp = RED_LED_AMPLITUDE_DEFAULT
        self.ir_amp = IR_LED_AMPLITUDE_DEFAULT
        self._last_agc_time = 0.0
        self.beat_detected_this_cycle = False

    def _select(self) -> None:
        select_mux_channel(self.bus, self.mux_channel)

    def setup(self) -> None:
        self._select()
        setup_sensor(self.bus, self.red_amp, self.ir_amp)

    def poll(self, now: float) -> list[tuple[tuple[int, int], float]]:
        self._select()
        if check_fifo_overflow(self.bus):
            self.detector.reset()

        samples = read_all_samples(self.bus)
        if not samples:
            return []

        n = len(samples)
        timestamps = [now - (n - 1 - i) * SAMPLE_PERIOD_SEC for i in range(n)]
        return list(zip(samples, timestamps))

    def maybe_run_agc(self, now: float) -> None:
        if now - self._last_agc_time < AGC_INTERVAL_SEC:
            return
        self._last_agc_time = now

        dc = self.detector.dc
        if dc is None:
            return

        changed = False
        if dc > AGC_TARGET_DC + AGC_DC_DEADBAND and self.ir_amp > LED_AMPLITUDE_MIN:
            self.ir_amp = max(LED_AMPLITUDE_MIN, self.ir_amp - AGC_STEP)
            self.red_amp = max(LED_AMPLITUDE_MIN, self.red_amp - AGC_STEP)
            changed = True
        elif dc < AGC_TARGET_DC - AGC_DC_DEADBAND and self.ir_amp < LED_AMPLITUDE_MAX:
            self.ir_amp = min(LED_AMPLITUDE_MAX, self.ir_amp + AGC_STEP)
            self.red_amp = min(LED_AMPLITUDE_MAX, self.red_amp + AGC_STEP)
            changed = True

        if changed:
            self._select()
            self.bus.write_byte_data(MAX30105_ADDRESS, REG_LED1_PA, self.red_amp)
            self.bus.write_byte_data(MAX30105_ADDRESS, REG_LED2_PA, self.ir_amp)


def main() -> None:
    print("=" * 85)
    print("  MAX30105 x3 Finger BPM Monitor (PCA9548A multiplexed) — v2")
    print("=" * 85)
    print(f"  Mux address        : 0x{PCA9548A_ADDRESS:02X}")
    print(f"  Sensor channels     : {MUX_CHANNELS}")
    print(f"  Sample rate         : {SAMPLE_RATE_SPS} sps")
    print(f"  Finger DC threshold : {FINGER_DC_THRESHOLD}")
    print(f"  Valid BPM range     : {MIN_BPM}-{MAX_BPM}")
    print(f"  LED AGC target DC   : {AGC_TARGET_DC}")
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

        _last_print = time.time()

        latest_ir = {s.label: None for s in sensors}
        latest_red = {s.label: None for s in sensors}
        error_msg = {s.label: None for s in sensors}

        try:
            while True:
                now = time.time()

                for s in sensors:
                    try:
                        timestamped_samples = s.poll(now)
                        error_msg[s.label] = None
                    except OSError as e:
                        error_msg[s.label] = str(e)
                        continue

                    for (red, ir), ts in timestamped_samples:
                        beat = s.detector.update(ir, ts)
                        latest_ir[s.label], latest_red[s.label] = ir, red

                        # Only register a visible beat if we have enough sample history to process BPM
                        if beat and s.detector.bpm() is not None:
                            s.beat_detected_this_cycle = True

                    s.maybe_run_agc(now)

                if now - _last_print >= 1.0:
                    _last_print = now
                    print("-" * 85)
                    for s in sensors:
                        beat_str = "*** BEAT" if s.beat_detected_this_cycle else ""
                        s.beat_detected_this_cycle = False  # Reset flag

                        if error_msg[s.label] is not None:
                            print(f"  {s.label:<16} I2C error: {error_msg[s.label]} (skipping this cycle)")
                        elif latest_ir[s.label] is None:
                            print(f"  {s.label:<16} no new samples")
                        elif not s.detector.finger_present(latest_ir[s.label]):
                            print(f"  {s.label:<16} no finger detected")
                        else:
                            bpm = s.detector.bpm()
                            if bpm is None:
                                bpm_str = "(collecting...)"
                            elif not s.detector.signal_quality_ok():
                                bpm_str = "(weak signal)"
                            else:
                                bpm_str = f"{bpm:.1f} BPM"

                            print(
                                f"  {s.label:<16} Red={latest_red[s.label]:<8} IR={latest_ir[s.label]:<8} "
                                f"PI={s.detector.last_perfusion_index:5.2f}% "
                                f"IRamp=0x{s.ir_amp:02X} {bpm_str:<16} {beat_str}"
                            )

                time.sleep(0.005)

        except KeyboardInterrupt:
            print("\nStopped.")
            for s in sensors:
                bpm = s.detector.bpm()
                if bpm:
                    print(f"{s.label}: final BPM estimate {bpm:.1f}")


if __name__ == "__main__":
    main()