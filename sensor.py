import collections
import glob
import json
import logging
import os
import statistics
import subprocess
import threading
import time

import adafruit_dht
try:
    import numpy as np
except ImportError:   # spectral detection needs numpy: pip install numpy
    np = None
import RPi.GPIO as GPIO
import board
import busio
import adafruit_scd4x
import package_max30105
import adafruit_tca9548a

#test

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Heartbeat signal-processing tuning constants
# (moved from the Flask incubator backend's MAX30105 integration)
# ---------------------------------------------------------------------------
SAMPLE_RATE_SPS   = 50
SAMPLE_PERIOD_SEC = 1.0 / SAMPLE_RATE_SPS

DC_ALPHA            = 0.02
LP1_ALPHA           = 0.35
LP2_ALPHA           = 0.35
ENVELOPE_DECAY      = 0.995
THRESHOLD_RATIO     = 0.5
MIN_AMPLITUDE       = 12
MIN_BPM             = 40
MAX_BPM             = 220
MIN_IBI_SEC         = 60.0 / MAX_BPM
MAX_IBI_SEC         = 60.0 / MIN_BPM
IBI_HISTORY_LEN     = 8
IBI_OUTLIER_FRAC    = 0.30
MIN_BEATS_FOR_BPM   = 3
TARGET_DC_THRESHOLD = 20000    # was FINGER_DC_THRESHOLD; repurposed as "egg present"
# "Present" must scale with LED power, or an empty sensor left at a high LED
# setting (the AGC raises it for a target, and only lowers it again once the
# sensor reports "absent") reads above a fixed threshold and stays stuck as
# "present" forever. Reflected IR is roughly proportional to LED amplitude,
# so compare IR counts PER LED STEP. From the 2026-11-04 CSV (default LED
# 0x1F = 31): empty sensors read ~100-365 counts/step (464 at worst, when
# disturbed); objects read ~1290-2850 counts/step once the AGC had settled.
# 700 sits between the two with margin both ways.
PRESENT_COUNTS_PER_LED_STEP = 700
MIN_PERFUSION_INDEX = 0.05

# After a target (finger/egg) has been gone this long, put the LEDs back to
# their power-on amplitude. Without this, the AGC leaves them wherever it
# last ramped them (often near max) and an EMPTY sensor then sees enough
# reflected IR off its own cover/surroundings to look "present".
LED_RESET_AFTER_ABSENT_S = 1.0

RED_LED_AMPLITUDE_DEFAULT = 0x1F
IR_LED_AMPLITUDE_DEFAULT  = 0x1F
LED_AMPLITUDE_MIN         = 0x04
LED_AMPLITUDE_MAX         = 0xFF
# Raised from 100k/15k: a reflected egg pulse is tiny (<~5 counts at 86k vs ~52
# counts of noise), so run the LEDs brighter. 18-bit full scale is 262143, so
# 170k +/- 20k leaves headroom before clipping. Revert to 100000/15000 if you
# ever see ir pinned at 262143.
AGC_TARGET_DC    = 170000
AGC_DC_DEADBAND  = 20000
AGC_STEP         = 4
AGC_INTERVAL_SEC = 1.0

# --- Heartbeat calibration (reset + re-learn) ---------------------------
# Measured from incubator-pulse-log-20261104-1557.csv (1 h log, 8 mux ch):
#   * Empty-sensor IR at the default LED current (0x1F) sat between
#     ~1.7k and ~11.3k counts (ch0 11.0k, ch1 1.9k, ch2 11.3k, ch3 3.0k,
#     ch4 5.7k, ch5 2.0k, ch6 1.7k), and only reached 14.4k when ch0 was
#     disturbed. TARGET_DC_THRESHOLD = 20000 therefore clears every idle
#     reading with margin and needs no change.
#   * Once something was placed on a sensor the AGC drove IR to the
#     ~100-113k AGC target for ALL of them -- real egg (ch1, ch4) and
#     non-living objects (ch2, ch6) alike -- so DC level can NOT tell a
#     heartbeat from a dead object. Only the pulse amplitude / perfusion
#     index can, and the log (1-minute averages, no waveform) doesn't
#     contain those. calibrate_heartbeat() measures them live instead,
#     using the known live / known dead eggs, and stores the result in
#     HEARTBEAT_CALIBRATION_FILE (re-loaded at every start).
HEARTBEAT_CALIBRATION_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "heartbeat_calibration.json"
)
CAL_SETTLE_S     = 60.0   # let the AGC ramp LED power before measuring
CAL_MEASURE_S    = 30.0   # window over which pulse statistics are collected
CAL_MIN_PRESENT  = 0.80   # each labelled egg must be 'present' this fraction of the window
CAL_MIN_SEPARATION = 1.25  # weakest live egg must beat the strongest dead one by this factor
CAL_MAX_SAMPLES  = 20000

# Factory values, kept so reset_heartbeat_calibration() can restore them.
_DEFAULT_THRESHOLDS = {
    "MIN_AMPLITUDE": MIN_AMPLITUDE,
    "MIN_PERFUSION_INDEX": MIN_PERFUSION_INDEX,
}


def _apply_thresholds(min_amplitude, min_perfusion_index):
    """Updates the module-level gates PulseDetector.update() reads each sample."""
    global MIN_AMPLITUDE, MIN_PERFUSION_INDEX
    MIN_AMPLITUDE = float(min_amplitude)
    MIN_PERFUSION_INDEX = float(min_perfusion_index)


def _load_saved_calibration():
    try:
        with open(HEARTBEAT_CALIBRATION_FILE, "r") as f:
            data = json.load(f)
        _apply_thresholds(data["MIN_AMPLITUDE"], data["MIN_PERFUSION_INDEX"])
        logger.info(
            "Loaded heartbeat calibration: MIN_AMPLITUDE=%.1f MIN_PERFUSION_INDEX=%.4f",
            MIN_AMPLITUDE, MIN_PERFUSION_INDEX,
        )
    except FileNotFoundError:
        pass
    except Exception:
        logger.exception("Ignoring unreadable %s", HEARTBEAT_CALIBRATION_FILE)


def _percentile(values, pct):
    v = sorted(values)
    return v[min(len(v) - 1, int(len(v) * pct / 100.0))]


# Seconds between sweeps over the 8 sensors. Must stay well under the FIFO's
# 32-sample depth divided by HB_FS (32 / 25 = 1.28 s). 0.5 s leaves a 2.5x
# margin; the old value (1 s at an un-averaged 100 samples/s) overflowed the
# FIFO every poll and made the spectral detector see its own 1 Hz polling as
# a ~60 BPM "heartbeat".
HEARTBEAT_POLL_INTERVAL = 0.5

# Heartbeat sensors are hot-pluggable: the poll loop keeps looking for ones
# that aren't mounted (never found at startup, unplugged, or dropped) and
# mounts them as soon as they answer on their mux channel.
HEARTBEAT_RESCAN_INTERVAL_S = 50.0  # how often to look for unmounted sensors
# A mounted sensor that hasn't completed a single successful read for this
# long is treated as gone: it is unmounted (so it disappears from the
# dashboard / data log and stops counting as an egg) and then picked up by
# the rescan again once it responds. Short I2C hiccups are ridden out.
HEARTBEAT_DROP_AFTER_S      = 5.0

# SCD40 sometimes isn't ready the instant the I2C bus comes up (needs a
# brief settle time after power-on, and the Pi's I2C block has a known
# clock-stretching weak spot that this sensor leans on) -- a couple of
# spaced-out attempts at startup rides out a boot-time hiccup without
# masking a genuinely absent/dead sensor.
SCD40_INIT_MAX_ATTEMPTS  = 3     # total attempts before giving up at startup
SCD40_INIT_RETRY_DELAY_S = 1.0   # gap between attempts

# If startup still exhausts all of the above, get_co2() retries once
# every this many seconds from then on (see _maybe_reinit_scd40()) --
# lets CO2 self-heal (e.g. once the sensor finishes an internal boot
# routine it was still doing, or a wiring issue gets fixed) without
# requiring the whole app to be restarted.
SCD40_REINIT_INTERVAL_S = 60.0

# The SCD40 only produces a new CO2 sample about every 5 s. If a read fails,
# keep serving the last good value for this long before reporting None.
SCD40_MAX_STALE_S = 150.0   # must comfortably exceed app.py's 60 s poll interval

# --- Debugging ---------------------------------------------------------
# When True, prints a running diagnostic line per egg (raw IR, DC baseline,
# signal amplitude, present/quality flags, current LED power) plus an
# explicit line every time a beat is confirmed, so you can watch a finger
# or egg actually being detected in real time from the console/log instead
# of only seeing the end result on the dashboard. Flip to False once things
# are working to quiet the logs back down.
DEBUG_HEARTBEAT        = False
DEBUG_LOG_INTERVAL_SEC = 1.0   # how often to print the snapshot line, per egg


# --- Spectral egg-heartbeat detector ------------------------------------
# Measured from raw captures: egg signal is far below the ~52-count noise, so
# a beat-by-beat peak detector cannot work. Instead the last HB_WINDOW_S of
# samples is Fourier-analysed; a steady heartbeat shows up as ONE narrow
# peak that rises well above the noise floor in the 60-330 BPM band
# (noise-only peaks reached ~2.4-3x the median; a real pulse needs to beat
# HB_SNR_THRESHOLD x). Watch "snr" on /api/pulse to tune it.
HB_FS             = float(package_max30105.SAMPLE_RATE_HZ)   # effective FIFO rate (ADC 100/s averaged by SAMPLE_AVERAGE)
HB_WINDOW_S       = 60.0    # analysis window (longer = can find weaker pulses, reacts slower)
HB_MIN_FILL_S     = 30.0    # first analysis once this much data is buffered
HB_ANALYZE_EVERY_S = 3.0
# BPM accuracy calibration. The MAX30105's sample clock is only accurate to a
# few percent, so the true FIFO rate differs slightly from HB_FS and every BPM
# is off by the same factor. finger_calibration.py compares this detector to a
# finger pulse oximeter and prints the value to put here (1.000 = no correction).
HB_BPM_SCALE      = 1.000
HB_MIN_BPM        = 60.0
HB_MAX_BPM        = 330.0
HB_SNR_THRESHOLD  = 4.5     # peak amplitude / median band amplitude
HB_LOCK_TOLERANCE = 0.06    # successive peaks must agree within 6%
HB_CONFIRM_HITS   = 3       # consecutive agreeing windows to report a BPM
HB_LOSE_AFTER     = 3       # consecutive failed windows before dropping it
HB_MAX_GAP_SAMPLES = int(5 * HB_FS)   # FIFO-overflow gaps up to 5 s are bridged by interpolation


class SpectralHeartbeatDetector:
    def __init__(self):
        self.reset()

    def reset(self):
        self.buf = collections.deque(maxlen=int(HB_WINDOW_S * HB_FS))
        self.since = 0
        self.cand = None
        self.hits = 0
        self.misses = 0
        self.bpm = None          # confirmed BPM, or None
        self.snr = 0.0           # latest peak / noise ratio
        self.peak_bpm = None     # latest strongest peak (even if unconfirmed)
        self.phase = 0.0
        self.last_t = None
        self.last_read = None
        self.poll_dt = None      # smoothed seconds between reads of this sensor
        self.overflows = 0
        self.filled = 0          # samples synthesised to bridge overflow gaps
        self.received = 0

    def clear_buffer(self):
        """Sample stream had a gap -- the old window is no longer contiguous."""
        self.buf.clear()
        self.since = 0

    def add(self, samples):
        self.buf.extend(samples)
        self.since += len(samples)

    def feed(self, samples, t_read, overflowed):
        """
        Adds freshly drained samples. If the sensor's 32-deep FIFO wrapped
        (we polled slower than ~0.3 s) some samples were lost: estimate how
        many from the elapsed time and bridge the gap by linear
        interpolation so the window keeps correct timing, rather than
        throwing the whole window away on every overflow.
        """
        if self.last_read is not None:
            dt = t_read - self.last_read
            self.poll_dt = dt if self.poll_dt is None else 0.9 * self.poll_dt + 0.1 * dt
        if overflowed:
            self.overflows += 1
            lost = 0
            if self.last_read is not None:
                lost = int(round((t_read - self.last_read) * HB_FS)) - len(samples)
            if self.buf and 0 < lost <= HB_MAX_GAP_SAMPLES:
                a, b = self.buf[-1], samples[0]
                self.buf.extend(a + (b - a) * (k + 1) / (lost + 1) for k in range(lost))
                self.since += lost
                self.filled += lost
            elif self.buf:
                self.clear_buffer()
        self.last_read = t_read
        self.received += len(samples)
        self.add(samples)

    def due(self):
        return (np is not None
                and len(self.buf) >= HB_MIN_FILL_S * HB_FS
                and self.since >= HB_ANALYZE_EVERY_S * HB_FS)

    def analyze(self):
        self.since = 0
        x = np.asarray(self.buf, dtype=float)
        k = int(HB_FS)                                # 1 s moving-average high-pass
        x = x - np.convolve(x, np.ones(k) / k, mode="same")
        w = np.hanning(len(x))
        a = np.abs(np.fft.rfft(x * w)) * 2.0 / w.sum()
        f = np.fft.rfftfreq(len(x), 1.0 / HB_FS) * 60.0 * HB_BPM_SCALE
        band = (f >= HB_MIN_BPM) & (f <= HB_MAX_BPM)
        ab, fb = a[band], f[band]
        i = int(np.argmax(ab))
        self.snr = float(ab[i] / max(np.median(ab), 1e-9))
        self.peak_bpm = float(fb[i])
        if self.snr >= HB_SNR_THRESHOLD:
            self.misses = 0
            if self.cand and abs(self.peak_bpm - self.cand) <= HB_LOCK_TOLERANCE * self.cand:
                self.hits += 1
            else:
                self.hits = 1
            self.cand = self.peak_bpm
            if self.hits >= HB_CONFIRM_HITS:
                self.bpm = (self.peak_bpm if self.bpm is None
                            else 0.5 * self.bpm + 0.5 * self.peak_bpm)
        else:
            self.hits = 0
            self.misses += 1
            if self.misses >= HB_LOSE_AFTER:
                self.bpm = None
                self.cand = None

    def advance(self, now):
        """Number of beats elapsed since the last call, at the locked rate
        (drives the dashboard's beat flash/count)."""
        beats = 0
        if self.bpm and self.last_t is not None:
            self.phase += (now - self.last_t) * self.bpm / 60.0
            beats = int(self.phase)
            self.phase -= beats
        self.last_t = now
        return beats


class PulseDetector:
    """
    AC-coupled peak detector with an adaptive envelope and an
    outlier-rejecting inter-beat-interval (IBI) history. Feed it raw IR
    samples + timestamps; it reports when a beat occurred and can produce
    a smoothed BPM estimate.

    Moved unchanged (aside from a rename of finger_present -> target_present)
    from the Flask incubator backend, where it originally processed a
    fingertip pulse-ox signal. The same envelope/threshold logic works for
    detecting a heartbeat signal reflected off an egg.
    """

    def __init__(self):
        self.reset()

    # Overridden per sample by the heartbeat loop (see PRESENT_COUNTS_PER_LED_STEP).
    present_threshold = TARGET_DC_THRESHOLD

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

    def target_present(self, ir_raw):
        """True when something (egg) is close/reflective enough to read.
        present_threshold is set each sample by the heartbeat loop from the
        current LED power (see PRESENT_COUNTS_PER_LED_STEP)."""
        return ir_raw > self.present_threshold

    def update(self, ir_raw: int, t: float) -> bool:
        if not self.target_present(ir_raw):
            self.reset()
            return False
        if self.dc is None:
            self.dc = float(ir_raw)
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
        if amplitude >= MIN_AMPLITUDE and self.signal_quality_ok():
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

    def _confirm_beat(self, t):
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
        return 60.0 / statistics.median(self.ibi_history)

    def signal_quality_ok(self):
        return self.last_perfusion_index >= MIN_PERFUSION_INDEX


class Sensor:
    """
    Wraps all incubator sensors:
      - DHT22 humidity/temperature
      - DS18B20 1-Wire temperature
      - SCD40 CO2 (I2C main line)
      - 8x MAX30105 heartbeat sensors, spread across one PCA9548A/TCA9548A
        mux (register-compatible clones of the same 8-channel I2C switch),
        each backed by a PulseDetector that turns raw IR samples into a
        live BPM + signal-quality estimate
      - Water level (HC-SR04 ultrasonic distance sensor on TRIG_PIN/ECHO_PIN)
    """

    NUM_EGGS = 8
    ONE_WIRE_BASE_DIR = "/sys/bus/w1/devices/"

    # HC-SR04 ultrasonic distance sensor. The tank is a 900 ml Pocari Sweat
    # bottle mounted UPSIDE DOWN: the sensor sits on the bottle's base (now
    # the top) facing straight down at the water surface, and the bottle's
    # opening (now the bottom) is screwed into the pipes. So a SHORT
    # distance = a FULL tank and a LONG distance = an EMPTY one. TRIG is a
    # normal 3.3V output; ECHO outputs 5V and MUST be stepped down before
    # reaching the Pi (e.g. a 1kOhm/2kOhm resistor voltage divider) -- Pi
    # GPIOs are not 5V tolerant and will be damaged by a direct connection.
    TRIG_PIN = 23
    ECHO_PIN = 24

    SPEED_OF_SOUND_CM_S = 34300.0   # ~343 m/s at room temperature
    ECHO_TIMEOUT_S       = 0.03     # ~4m round trip is HC-SR04's rated max range
    TRIGGER_PULSE_S      = 0.00001  # 10us trigger pulse per datasheet

    WATER_TANK_CAPACITY_ML = 900.0

    # --- Calibration: MEASURE THESE on your bottle -----------------------
    # Pairs of (distance_cm from the sensor face to the water surface,
    # volume_ml of water in the bottle at that distance), any order.
    # The bottle is not a straight tube -- the neck and shoulder near the
    # opening hold little water per cm, the body holds a lot -- so a table
    # is far more accurate than one straight line. Fill it in by pouring
    # in known amounts (e.g. 0, 100, 300, 500, 700, 900 ml) and noting the
    # distance printed each time. The two end points below are PLACEHOLDERS:
    #   * 3 cm  = full (keep the surface >= ~2.5 cm from the sensor: the
    #             HC-SR04 can't measure closer than ~2 cm)
    #   * 20 cm = empty (a guess -- use the distance with the bottle empty
    #             and the pipe fitting in place)
    # Measured: empty bottle reads 10.05 cm (very stable). The full end
    # (3 cm) and everything in between is still the straight-line estimate
    # until 300/600/900 ml distances are measured via /api/water/debug.
    WATER_CALIBRATION = [
        (3.6,  900.0),
        (10.0,   0.0),
    ]

    # Level thresholds, in ml, for the 3-state reading get_water() returns
    # (0 = LOW, 1 = OK, 2 = FULL). Hysteresis is not applied here --
    # control.py's own throttling/burst logic handles repeat triggers.
    WATER_LOW_ML  = 150.0
    WATER_FULL_ML = 850.0

    # One HC-SR04 ping is noisy inside a narrow bottle (the 15-degree beam
    # clips the walls and shoulder and gives stray short echoes). Each
    # reading fires this many pings and takes the MEDIAN. The HC-SR04
    # needs ~60 ms between pings, so a reading takes about
    # WATER_SAMPLES * WATER_PING_GAP_S seconds.
    WATER_SAMPLES    = 5
    WATER_PING_GAP_S = 0.07

    # Echoes closer than this are inside the HC-SR04's blind zone: treated
    # as "water is right at the sensor" (FULL) rather than discarded.
    WATER_MIN_VALID_CM = 2.0

    def __init__(self):
        _load_saved_calibration()
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        # DHT22, DS18B20, and the HC-SR04 are each read from more than one
        # thread too (app.py's background loop and control.py's control
        # loop both call get_humidity()/get_temperature(), and both
        # app.py and control.py's _update_water_valve() call get_water()
        # on their own independent ~5s timers). Unlike the I2C devices,
        # none of these have any Adafruit-library-level locking to fall
        # back on -- DHT22 and the HC-SR04 are raw bit-banged GPIO timing
        # loops that will corrupt each other if two threads hit them at
        # once, and even the DS18B20's sysfs read can trigger overlapping
        # conversions if two threads open it at the same moment. One lock
        # per physical sensor keeps each of these to one reader at a time.
        self._dht_lock      = threading.Lock()
        self._onewire_lock  = threading.Lock()
        self._water_lock    = threading.Lock()

        # The DHT22 is powered through an IRLZ44N MOSFET (gate = DHT22_POWER_PIN)
        # so it can be rebooted by cutting its power -- see _power_cycle_dht().
        # Power it up first and give it a moment to boot before creating the
        # adafruit_dht object.
        GPIO.setup(self.DHT22_POWER_PIN, GPIO.OUT, initial=GPIO.HIGH)
        time.sleep(self.DHT_POWER_ON_SETTLE_S)
        self.dht_sensor = adafruit_dht.DHT22(self.DHT22_PIN, use_pulseio=False)
        # Last good DHT22 reading. A background thread (_dht_loop) polls the
        # sensor every DHT_POLL_INTERVAL_S and get_humidity() just serves
        # this cache, so it doesn't matter how often app.py / control.py ask.
        self._dht_cache_lock    = threading.Lock()
        self._last_humidity     = None
        self._last_humidity_ts  = 0.0
        # Auto-recovery bookkeeping (see _power_cycle_dht()).
        self._dht_consecutive_fails   = 0
        self._last_dht_err_log_ts     = 0.0
        self._last_dht_power_cycle_ts = 0.0
        self._dht_stop   = threading.Event()
        self._dht_thread = threading.Thread(target=self._dht_loop, daemon=True)
        self._dht_thread.start()

        self._load_onewire_kernel_modules()
        self._check_onewire_devices()

        # Single lock guarding every transaction on the shared I2C bus --
        # the SCD40 (main line) and all 8 muxed MAX30105s sit on the same
        # physical bus, and three different threads end up touching it:
        # this class's own heartbeat thread (~50Hz), app.py's background
        # poll thread (get_co2(), every 5s), and control.py's control
        # loop (get_co2()/get_humidity() via _update_ventilation(),
        # also roughly every 5s on its own independent clock). The
        # individual Adafruit drivers each lock around their own
        # transactions internally, but nothing previously stopped e.g. a
        # heartbeat read and a CO2 read from being issued back-to-back
        # from two threads with no ordering guarantee at all. Grabbing
        # this lock around every I2C call below makes that explicit and
        # doesn't rely on library internals to get it right.
        self._i2c_lock = threading.Lock()

        self.i2c = None
        self.scd40 = None
        # Last good SCD40 reading, served between the sensor's ~5 s samples
        # and through brief read hiccups (see get_co2()).
        self._last_co2    = None
        self._last_co2_ts = 0.0
        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
        except Exception:
            logger.exception("Failed to initialize I2C bus")
            self.i2c = None

        if self.i2c is not None:
            self._init_scd40(attempts=SCD40_INIT_MAX_ATTEMPTS, delay_s=SCD40_INIT_RETRY_DELAY_S)
        self._last_scd40_reinit_attempt = time.time()

        # 8 individual heartbeat sensors, one per egg
        self.heartbeat_sensors = [None] * self.NUM_EGGS
        self._mux = None  # created lazily by _get_mux(); kept so rescans reuse it
        if self.i2c is not None:
            self._setup_multiplexed_heartbeats()
        else:
            logger.warning("Skipping heartbeat sensor setup: no I2C bus available")

        # --- Heartbeat signal processing state -----------------------------
        self._pulse_detectors = [PulseDetector() for _ in range(self.NUM_EGGS)]
        self._spectral = [SpectralHeartbeatDetector() for _ in range(self.NUM_EGGS)]
        if np is None:
            logger.error("numpy missing: heartbeat detection disabled (pip install numpy)")
        self._heartbeat_lock = threading.Lock()
        self._heartbeat_state = {
            egg_id: {"present": False, "bpm": None, "ir": 0, "quality_ok": False,
                     "snr": 0.0, "peak_bpm": None, "buf_s": 0.0,
                     "poll_hz": None, "overflows": 0, "gap_filled_pct": 0.0}
            for egg_id in range(self.NUM_EGGS)
        }
        # Transient per-egg "a beat happened since this was last read" flags.
        # Consumed (read + cleared) via get_and_clear_beat_flags() so the API
        # layer can report a one-shot beat event to the frontend without it
        # getting stuck permanently True or missed between polls.
        self._beat_flags = [False] * self.NUM_EGGS
        # Monotonic per-egg count of confirmed heartbeats. Unlike the one-shot
        # flags above, reading this does not consume anything, so any number
        # of dashboards (laptop + the Pi's own screen) can each detect a new
        # beat by noticing the number changed.
        self._beat_counts = [0] * self.NUM_EGGS

        self._ir_amps  = [IR_LED_AMPLITUDE_DEFAULT  for _ in range(self.NUM_EGGS)]
        self._red_amps = [RED_LED_AMPLITUDE_DEFAULT for _ in range(self.NUM_EGGS)]
        self._last_agc = [0.0 for _ in range(self.NUM_EGGS)]
        self._hb_absent_since = [None for _ in range(self.NUM_EGGS)]
        self._last_debug_log = [0.0 for _ in range(self.NUM_EGGS)]

        # Hot-plug bookkeeping (see _rescan_heartbeat_sensors / the poll loop)
        self._hb_last_ok     = [time.time() for _ in range(self.NUM_EGGS)]
        self._hb_fail_logged = [False for _ in range(self.NUM_EGGS)]
        self._last_hb_rescan = time.time()

        # Calibration capture state (see calibrate_heartbeat()).
        self._cal_active  = False
        self._cal_samples = {}   # egg_id -> [(amplitude, perfusion_index), ...] while present
        self._cal_polls   = {}   # egg_id -> total samples seen in the window
        self._cal_lock    = threading.Lock()
        self.calibration_status = {"state": "idle"}

        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True
        )
        self._heartbeat_thread.start()

        # Water level: HC-SR04 ultrasonic distance sensor. TRIG is an
        # output we pulse to fire a ping; ECHO is an input we time to
        # compute distance. Reads live in get_water() rather than being
        # cached, same as the other sensors.
        self._water_sensor_ready = False
        try:
            GPIO.setup(self.TRIG_PIN, GPIO.OUT)
            GPIO.setup(self.ECHO_PIN, GPIO.IN)
            GPIO.output(self.TRIG_PIN, GPIO.LOW)
            time.sleep(0.05)  # let the sensor settle before first ping
            self._water_sensor_ready = True
        except Exception:
            logger.exception(
                "Failed to set up HC-SR04 water level sensor on GPIO%d/GPIO%d",
                self.TRIG_PIN, self.ECHO_PIN,
            )

    def _load_onewire_kernel_modules(self):
        for module in ("w1-gpio", "w1-therm"):
            try:
                subprocess.run(
                    ["sudo", "modprobe", module], check=True, capture_output=True
                )
            except (subprocess.CalledProcessError, FileNotFoundError):
                logger.exception("Failed to load kernel module: %s", module)

    def _check_onewire_devices(self):
        """
        One-time startup check so a DS18B20 that isn't showing up reads as
        a clear, actionable log message instead of just silent None
        readings from get_temperature() later. modprobe'ing w1-gpio/w1-therm
        isn't enough by itself -- 1-Wire also has to be enabled at the OS
        level (dtoverlay=w1-gpio in /boot/config.txt, followed by a reboot)
        before any 28-xxxxxxxxxxxx device folder will ever appear here.
        """
        found = glob.glob(self.ONE_WIRE_BASE_DIR + "28*")
        if found:
            logger.info("DS18B20 detected on the 1-Wire bus: %s", found[0].rsplit("/", 1)[-1])
        else:
            logger.warning(
                "No DS18B20 found under %s28*. If one is physically wired up, check: "
                "(1) 'dtoverlay=w1-gpio' is in /boot/config.txt and the Pi has been "
                "rebooted since, (2) the data line has a 4.7k pull-up resistor to "
                "3.3V, (3) the sensor is on the GPIO pin the overlay expects "
                "(GPIO4 by default). get_temperature() will return None until this "
                "resolves.",
                self.ONE_WIRE_BASE_DIR,
            )

    def _get_mux(self, quiet=False):
        """
        Returns the shared PCA9548A/TCA9548A mux object, creating it on first
        use (and again later if it was missing). None if it isn't answering.
        Caller must hold self._i2c_lock.
        """
        if self._mux is not None:
            return self._mux
        try:
            self._mux = adafruit_tca9548a.TCA9548A(self.i2c, address=0x70)
        except Exception as exc:
            if quiet:
                logger.debug("Multiplexer not available: %s", exc)
            else:
                logger.exception("Multiplexer initialization failed")
            self._mux = None
        return self._mux

    def _try_mount_heartbeat(self, egg_id, quiet=False):
        """
        Tries to bring up the MAX30105 on this egg's mux channel. Returns the
        ready driver instance, or None if nothing answered. quiet=True is
        for the periodic rescan, so an empty channel doesn't spam the log.
        Caller must hold self._i2c_lock.
        """
        mux = self._get_mux(quiet=quiet)
        if mux is None:
            return None
        try:
            sensor_instance = package_max30105.MAX30105(mux[egg_id])
            sensor_instance.setup()
            sensor_instance.set_led_mode(2)  # Red + IR
            return sensor_instance
        except Exception as exc:
            if quiet:
                logger.debug("No heartbeat sensor on egg #%d channel: %s", egg_id, exc)
            else:
                logger.warning(
                    "No heartbeat sensor found for egg #%d (%s) -- will keep looking "
                    "every %.0f s", egg_id, exc, HEARTBEAT_RESCAN_INTERVAL_S,
                )
            return None

    def _setup_multiplexed_heartbeats(self):
        """
        Startup pass: configures a single 8-channel I2C multiplexer (PCA9548A
        hardware -- register-compatible with the TCA9548A this library was
        written for, same default address 0x70) to spread the 8 MAX30105
        sensors across separate channels, avoiding I2C address conflicts.
        Sensors that aren't found here aren't given up on: the heartbeat
        loop keeps rescanning (see _rescan_heartbeat_sensors).
        """
        with self._i2c_lock:
            if self._get_mux() is None:
                return
            for egg_id in range(self.NUM_EGGS):
                sensor_instance = self._try_mount_heartbeat(egg_id)
                if sensor_instance is not None:
                    self.heartbeat_sensors[egg_id] = sensor_instance
                    logger.info("Mounted heartbeat sensor for egg #%d", egg_id)

    def _reset_heartbeat_state(self, egg_id):
        """Clears one egg's detector / live state / AGC back to power-on defaults."""
        self._pulse_detectors[egg_id].reset()
        self._spectral[egg_id].reset()
        with self._heartbeat_lock:
            self._heartbeat_state[egg_id] = {
                "present": False, "bpm": None, "ir": 0, "quality_ok": False,
                "snr": 0.0, "peak_bpm": None, "buf_s": 0.0,
                "poll_hz": None, "overflows": 0, "gap_filled_pct": 0.0,
            }
            self._beat_flags[egg_id] = False
        self._ir_amps[egg_id]  = IR_LED_AMPLITUDE_DEFAULT
        self._red_amps[egg_id] = RED_LED_AMPLITUDE_DEFAULT
        self._last_agc[egg_id] = 0.0
        self._hb_absent_since[egg_id] = None

    def _rescan_heartbeat_sensors(self):
        """
        Looks for heartbeat sensors on every channel that doesn't currently
        have one mounted, and mounts any that answer. Runs periodically from
        the heartbeat loop, so a sensor that was missing at startup, got
        unplugged, or browned out and was dropped comes back automatically
        (setup() re-initialises it from scratch each time).
        """
        if self.i2c is None:
            return
        for egg_id in range(self.NUM_EGGS):
            if self._heartbeat_stop.is_set():
                return
            if self.heartbeat_sensors[egg_id] is not None:
                continue
            with self._i2c_lock:
                sensor_instance = self._try_mount_heartbeat(egg_id, quiet=True)
            if sensor_instance is None:
                continue
            self._reset_heartbeat_state(egg_id)
            self._hb_last_ok[egg_id]     = time.time()
            self._hb_fail_logged[egg_id] = False
            self.heartbeat_sensors[egg_id] = sensor_instance
            logger.info("Heartbeat sensor for egg #%d connected", egg_id)

    def _heartbeat_loop(self):
        """
        Background poll loop: reads each connected MAX30105's current IR
        sample, feeds it through that egg's PulseDetector, and updates the
        live state dict with BPM / presence / signal quality. Also records
        a one-shot beat flag whenever the detector confirms a new beat, and
        runs a light AGC pass that nudges LED current toward a target DC
        level so differences in shell thickness/sensor distance don't clip
        or starve the signal (moved from the Flask backend's pulse thread).
        """
        while not self._heartbeat_stop.is_set():
            now = time.time()

            # Keep looking for sensors that aren't mounted (hot-plug).
            if now - self._last_hb_rescan >= HEARTBEAT_RESCAN_INTERVAL_S:
                self._last_hb_rescan = now
                try:
                    self._rescan_heartbeat_sensors()
                except Exception:
                    logger.exception("Heartbeat rescan failed -- will retry")

            for egg_id, sensor_instance in enumerate(self.heartbeat_sensors):
                if sensor_instance is None:
                    continue

                try:
                    with self._i2c_lock:
                        samples, overflowed = sensor_instance.read_fifo()
                    t_read = time.time()
                except Exception as exc:
                    # One short line at the start of a failure streak instead
                    # of a full traceback on every one of ~50 polls/second.
                    if not self._hb_fail_logged[egg_id]:
                        self._hb_fail_logged[egg_id] = True
                        logger.warning(
                            "Heartbeat sensor read failed for egg #%d: %s", egg_id, exc
                        )
                    if now - self._hb_last_ok[egg_id] >= HEARTBEAT_DROP_AFTER_S:
                        # Silent too long: treat it as unplugged / dead. Unmount
                        # so it stops showing up and counting, and let the
                        # periodic rescan re-mount (and re-setup) it when it
                        # answers again.
                        logger.error(
                            "Heartbeat sensor for egg #%d stopped responding -- "
                            "unmounting it; will keep scanning for it", egg_id
                        )
                        self.heartbeat_sensors[egg_id] = None
                        self._hb_fail_logged[egg_id] = False
                        self._reset_heartbeat_state(egg_id)
                    continue
                self._hb_last_ok[egg_id] = now
                if self._hb_fail_logged[egg_id]:
                    self._hb_fail_logged[egg_id] = False
                    logger.info("Heartbeat sensor for egg #%d is responding again", egg_id)

                # Everything below reads cleanly off ir_raw and pure Python
                # state, EXCEPT the AGC amplitude write further down, which
                # goes back out over I2C. An uncaught exception anywhere in
                # this per-egg block used to be fatal to the *entire*
                # background thread -- daemon=True means nothing restarts
                # it, so one bad write here silently stopped heartbeat
                # polling for every egg for the rest of the process's life
                # (see the AGC try/except below for the specific case that
                # actually happened). Wrapping the whole per-egg body is a
                # blanket guard against that class of bug recurring
                # somewhere else in here later.
                try:
                    if not samples:
                        continue
                    ir_raw = samples[-1]
                    if ir_raw == 0:
                        # The driver returns 0 to mean "no new FIFO sample
                        # was ready this poll", not a literal IR reading of
                        # zero. Feeding that into the detector as a real
                        # sample was forcing a reset() almost every cycle
                        # (0 is always below TARGET_DC_THRESHOLD), which
                        # wiped dc/envelope state constantly and kept the
                        # AGC ramp from ever kicking in -- so LED power
                        # never came up enough to register a finger/egg.
                        # Just skip this egg for now and pick it up on the
                        # next poll instead.
                        continue

                    detector = self._pulse_detectors[egg_id]
                    # The old peak detector still tracks DC level for presence
                    # and the AGC; its beat/BPM output is no longer used.
                    detector.present_threshold = max(
                        TARGET_DC_THRESHOLD,
                        PRESENT_COUNTS_PER_LED_STEP * self._ir_amps[egg_id],
                    )
                    n_s = len(samples)
                    for j, smp in enumerate(samples):
                        detector.update(smp, now - (n_s - 1 - j) / HB_FS)
                    present = detector.target_present(ir_raw)

                    spec = self._spectral[egg_id]
                    beat, bpm = False, None
                    if present:
                        spec.feed(samples, t_read, overflowed)
                        if spec.due():
                            spec.analyze()
                        n_beats = spec.advance(now)
                        beat = n_beats > 0
                        bpm = spec.bpm
                    else:
                        spec.reset()

                    if self._cal_active:
                        self._record_calibration_sample(egg_id, present, detector)

                    # Target gone: after a short debounce, restore the LEDs
                    # to their default power so the AGC's high setting from
                    # the last finger/egg doesn't make an empty sensor read
                    # as "present" and report noise as a heartbeat.
                    if present:
                        self._hb_absent_since[egg_id] = None
                    else:
                        if self._hb_absent_since[egg_id] is None:
                            self._hb_absent_since[egg_id] = now
                        elif (
                            now - self._hb_absent_since[egg_id] >= LED_RESET_AFTER_ABSENT_S
                            and (
                                self._ir_amps[egg_id]  != IR_LED_AMPLITUDE_DEFAULT
                                or self._red_amps[egg_id] != RED_LED_AMPLITUDE_DEFAULT
                            )
                        ):
                            self._ir_amps[egg_id]  = IR_LED_AMPLITUDE_DEFAULT
                            self._red_amps[egg_id] = RED_LED_AMPLITUDE_DEFAULT
                            try:
                                with self._i2c_lock:
                                    sensor_instance.set_pulse_amplitude_red(self._red_amps[egg_id])
                                    sensor_instance.set_pulse_amplitude_ir(self._ir_amps[egg_id])
                                logger.info("Egg #%d: target removed -- LED power reset to default", egg_id)
                            except AttributeError:
                                pass
                            except Exception:
                                logger.exception("Failed to reset LED amplitude for egg #%d", egg_id)

                    with self._heartbeat_lock:
                        self._heartbeat_state[egg_id] = {
                            "present":    present,
                            "bpm":        round(bpm, 1) if bpm else None,
                            "ir":         ir_raw,
                            "quality_ok": bpm is not None,
                            "buf_s":      round(len(spec.buf) / HB_FS, 1),
                            "poll_hz":    round(1.0 / spec.poll_dt, 1) if spec.poll_dt else None,
                            "overflows":  spec.overflows,
                            "gap_filled_pct": round(100.0 * spec.filled / max(spec.filled + spec.received, 1), 1),
                            "snr":        round(spec.snr, 2),
                            "peak_bpm":   round(spec.peak_bpm, 1) if spec.peak_bpm else None,
                        }
                        if beat:
                            self._beat_flags[egg_id] = True
                            self._beat_counts[egg_id] += max(1, n_beats)

                    if beat:
                        # Fires exactly once per confirmed heartbeat -- if
                        # you see these lines while your finger/egg is on
                        # the sensor, the detector is genuinely finding a
                        # pulse, not just flagging "present" from a steady
                        # DC level.
                        logger.info(
                            "[heartbeat] egg #%d BEAT  ir=%d  dc=%.0f  "
                            "amplitude=%.0f  bpm=%s",
                            egg_id, ir_raw, detector.dc or 0.0,
                            detector.env_max - detector.env_min,
                            f"{bpm:.1f}" if bpm else "warming up",
                        )

                    if DEBUG_HEARTBEAT and now - self._last_debug_log[egg_id] >= DEBUG_LOG_INTERVAL_SEC:
                        self._last_debug_log[egg_id] = now
                        logger.info(
                            "[heartbeat] egg #%d  ir=%d  dc=%s  amplitude=%.0f  "
                            "present=%s  quality_ok=%s  led(red=0x%02X ir=0x%02X)",
                            egg_id,
                            ir_raw,
                            f"{detector.dc:.0f}" if detector.dc is not None else "None",
                            detector.env_max - detector.env_min,
                            present,
                            detector.signal_quality_ok(),
                            self._red_amps[egg_id],
                            self._ir_amps[egg_id],
                        )

                    # AGC
                    if (
                        now - self._last_agc[egg_id] >= AGC_INTERVAL_SEC
                        and detector.dc is not None
                    ):
                        self._last_agc[egg_id] = now
                        dc = detector.dc
                        changed = False
                        if (
                            dc > AGC_TARGET_DC + AGC_DC_DEADBAND
                            and self._ir_amps[egg_id] > LED_AMPLITUDE_MIN
                        ):
                            self._ir_amps[egg_id] = max(
                                LED_AMPLITUDE_MIN, self._ir_amps[egg_id] - AGC_STEP
                            )
                            self._red_amps[egg_id] = max(
                                LED_AMPLITUDE_MIN, self._red_amps[egg_id] - AGC_STEP
                            )
                            changed = True
                        elif (
                            dc < AGC_TARGET_DC - AGC_DC_DEADBAND
                            and self._ir_amps[egg_id] < LED_AMPLITUDE_MAX
                        ):
                            self._ir_amps[egg_id] = min(
                                LED_AMPLITUDE_MAX, self._ir_amps[egg_id] + AGC_STEP
                            )
                            self._red_amps[egg_id] = min(
                                LED_AMPLITUDE_MAX, self._red_amps[egg_id] + AGC_STEP
                            )
                            changed = True
                        if changed:
                            try:
                                with self._i2c_lock:
                                    sensor_instance.set_pulse_amplitude_red(
                                        self._red_amps[egg_id]
                                    )
                                    sensor_instance.set_pulse_amplitude_ir(
                                        self._ir_amps[egg_id]
                                    )
                            except AttributeError:
                                # Some max30105 driver versions don't expose
                                # these setters -- AGC just becomes a no-op.
                                pass
                            except Exception:
                                # This is the one that actually happened: an
                                # I2C hiccup (OSError, RuntimeError, etc.)
                                # writing the new LED amplitude went uncaught
                                # here, escaped the loop, and killed the
                                # whole daemon _heartbeat_loop thread --
                                # silently stopping heartbeat polling for
                                # every egg for the rest of the process's
                                # life. Log and skip; we'll just try again
                                # next AGC_INTERVAL_SEC.
                                logger.exception(
                                    "Failed to update LED amplitude for egg #%d", egg_id
                                )
                except Exception:
                    logger.exception(
                        "Unexpected error processing egg #%d this cycle -- skipping",
                        egg_id,
                    )

            time.sleep(HEARTBEAT_POLL_INTERVAL)

    # DHT22 data pin: GPIO27 (header pin 13), board.D27. Free per
    # control.py's pin map. Change here (and the wire) to move it again.
    DHT22_PIN = board.D27

    # DHT22 power switch: GPIO6 (header pin 31) -> 220 ohm -> IRLZ44N gate,
    # with a 10k pull-down gate->GND so the sensor stays OFF while the Pi
    # boots/shuts down. Low-side switch (the IRLZ44N is N-channel):
    #     3.3V -> DHT22 VCC      DHT22 GND -> IRLZ44N Drain
    #     IRLZ44N Source -> Pi GND      (data pin + 4.7k-10k pull-up unchanged)
    # GPIO HIGH = DHT22 powered, LOW = unpowered. GPIO6 was free per control.py.
    DHT22_POWER_PIN = 6

    DHT_POLL_INTERVAL_S = 30   # how often the DHT22 is read
    # Keep serving the last good humidity this long (5 polls) so one or two
    # bad reads, or a power-cycle, don't make the reading drop to None.
    DHT_MAX_STALE_S = 150
    # This many failed polls IN A ROW (3 x 30 s = 90 s) = treat the sensor as
    # disconnected/wedged and reboot it through the MOSFET. A single checksum
    # error is normal for a DHT22 and does not count as a disconnect.
    DHT_FAILS_BEFORE_POWER_CYCLE = 3
    # DHT22 reads on the Pi often fail on timing alone (the driver bit-bangs
    # the pin), especially if the Pi is hot or under-volted -- a normal
    # RuntimeError ("full buffer", "checksum") doesn't mean it's disconnected.
    # So each poll tries up to DHT_READ_ATTEMPTS times, DHT_RETRY_GAP_S apart
    # (the sensor needs >= 2 s between reads), and only counts as FAILED for
    # the power-cycle logic if every attempt failed.
    DHT_READ_ATTEMPTS = 5
    DHT_RETRY_GAP_S   = 2.5
    DHT_POWER_OFF_S = 2.0              # how long power is cut (lets VCC fully collapse)
    DHT_POWER_ON_SETTLE_S = 2.0        # boot time after power returns, before reading
    DHT_POWER_CYCLE_MIN_INTERVAL_S = 60  # never reboot more often than this

    def _power_cycle_dht(self):
        """
        Reboots the DHT22 by switching its power off and on through the
        IRLZ44N, then re-creates the adafruit_dht object on the same pin.
        Rate-limited by DHT_POWER_CYCLE_MIN_INTERVAL_S.
        """
        now = time.time()
        if now - self._last_dht_power_cycle_ts < self.DHT_POWER_CYCLE_MIN_INTERVAL_S:
            return
        self._last_dht_power_cycle_ts = now
        logger.warning(
            "DHT22 failed %d reads in a row -- power-cycling it via the MOSFET",
            self._dht_consecutive_fails,
        )
        with self._dht_lock:
            if self.dht_sensor is not None:
                try:
                    self.dht_sensor.exit()
                except Exception:
                    logger.debug("DHT22 exit() during power cycle failed", exc_info=True)
                self.dht_sensor = None
            try:
                GPIO.output(self.DHT22_POWER_PIN, GPIO.LOW)
                time.sleep(self.DHT_POWER_OFF_S)
                GPIO.output(self.DHT22_POWER_PIN, GPIO.HIGH)
                time.sleep(self.DHT_POWER_ON_SETTLE_S)
            except Exception:
                logger.exception("Failed to switch DHT22 power")
            try:
                self.dht_sensor = adafruit_dht.DHT22(self.DHT22_PIN, use_pulseio=False)
                logger.info("DHT22 rebooted -- waiting for a good read")
            except Exception:
                logger.exception("DHT22 reinitialization failed -- will retry")
        self._dht_consecutive_fails = 0

    def _read_dht_once(self):
        """
        One DHT22 humidity read, retried up to DHT_READ_ATTEMPTS times within
        this call. Returns None only if every attempt failed.
        """
        for attempt in range(self.DHT_READ_ATTEMPTS):
            if self._dht_stop.is_set():
                return None
            try:
                with self._dht_lock:
                    if self.dht_sensor is None:
                        return None
                    humidity = self.dht_sensor.humidity
                if humidity is not None:
                    return humidity
            except RuntimeError as exc:
                # Normal for a DHT22 now and then; "check wiring" = no
                # response at all. Logged at most every 30 s.
                if (attempt == self.DHT_READ_ATTEMPTS - 1
                        and time.time() - self._last_dht_err_log_ts >= 30):
                    self._last_dht_err_log_ts = time.time()
                    logger.warning(
                        "DHT22: all %d read attempts failed (last error: %s)",
                        self.DHT_READ_ATTEMPTS, exc,
                    )
            except Exception:
                logger.exception("Failed to read humidity")
            if attempt < self.DHT_READ_ATTEMPTS - 1:
                self._dht_stop.wait(self.DHT_RETRY_GAP_S)
        return None

    def _dht_loop(self):
        """Background thread: reads the DHT22 every DHT_POLL_INTERVAL_S."""
        while not self._dht_stop.is_set():
            humidity = self._read_dht_once()
            if humidity is not None:
                if self._dht_consecutive_fails >= self.DHT_FAILS_BEFORE_POWER_CYCLE:
                    logger.info("DHT22 is reading again")
                self._dht_consecutive_fails = 0
                with self._dht_cache_lock:
                    self._last_humidity    = humidity
                    self._last_humidity_ts = time.time()
            else:
                self._dht_consecutive_fails += 1
                if self._dht_consecutive_fails >= self.DHT_FAILS_BEFORE_POWER_CYCLE:
                    self._power_cycle_dht()
            self._dht_stop.wait(self.DHT_POLL_INTERVAL_S)

    def get_humidity(self):
        """
        Returns the latest DHT22 humidity (read every DHT_POLL_INTERVAL_S by
        the background thread), or None if there has been no good reading
        for DHT_MAX_STALE_S seconds. Never touches the sensor itself, so it
        is cheap and safe to call from any thread as often as you like.
        """
        with self._dht_cache_lock:
            if (self._last_humidity is not None
                    and time.time() - self._last_humidity_ts < self.DHT_MAX_STALE_S):
                return self._last_humidity
        return None

    # DS18B20 hardening. A single read can fail (CRC "NO"), or return 85.0,
    # the chip's power-on-reset value, after a power dip / electrical noise.
    # So each call retries a few times and rejects impossible values.
    ONEWIRE_READ_ATTEMPTS = 3
    ONEWIRE_RETRY_GAP_S = 0.2
    ONEWIRE_POWER_ON_RESET_C = 85.0
    ONEWIRE_VALID_MIN_C = -40.0
    ONEWIRE_VALID_MAX_C = 80.0

    def get_temperature(self):
        """Reads the DS18B20 1-Wire temperature sensor. Retries on a bad
        checksum and rejects the 85.0 reset value / out-of-range readings.
        Returns None if no valid reading could be obtained."""
        for attempt in range(self.ONEWIRE_READ_ATTEMPTS):
            try:
                with self._onewire_lock:
                    device_folders = glob.glob(self.ONE_WIRE_BASE_DIR + "28*")
                    if not device_folders:
                        return None   # not detected at all; retrying won't help
                    with open(device_folders[0] + "/w1_slave", "r") as f:
                        lines = f.readlines()

                if len(lines) >= 2 and lines[0].strip()[-3:] == "YES":
                    equals_pos = lines[1].find("t=")
                    if equals_pos != -1:
                        temp_c = float(lines[1][equals_pos + 2:]) / 1000.0
                        if (temp_c != self.ONEWIRE_POWER_ON_RESET_C
                                and self.ONEWIRE_VALID_MIN_C < temp_c < self.ONEWIRE_VALID_MAX_C):
                            return temp_c
                        logger.warning("DS18B20 returned invalid value %.3fC -- discarding", temp_c)
            except Exception:
                logger.exception("Failed to read 1-Wire temperature")
            if attempt < self.ONEWIRE_READ_ATTEMPTS - 1:
                time.sleep(self.ONEWIRE_RETRY_GAP_S)
        logger.warning("DS18B20: no valid reading after %d attempts", self.ONEWIRE_READ_ATTEMPTS)
        return None

    def _init_scd40(self, attempts=1, delay_s=0.0):
        """
        (Re)initializes the SCD40, trying up to `attempts` times with
        `delay_s` between them. Shared by __init__ (multiple spaced-out
        attempts, to ride out the sensor's brief post-power-up settle
        time) and _maybe_reinit_scd40() (a single attempt, since that's
        already throttled to once every SCD40_REINIT_INTERVAL_S -- see
        below). Sets self.scd40 on success, leaves/sets it to None on
        failure. Returns True/False accordingly.
        """
        for attempt in range(1, attempts + 1):
            try:
                with self._i2c_lock:
                    self.scd40 = adafruit_scd4x.SCD4X(self.i2c)
                    self.scd40.start_periodic_measurement()
                if attempt > 1:
                    logger.info("SCD40 initialized on attempt %d/%d", attempt, attempts)
                return True
            except Exception:
                self.scd40 = None
                if attempt < attempts:
                    logger.warning(
                        "SCD40 init attempt %d/%d failed, retrying in %.1fs",
                        attempt, attempts, delay_s, exc_info=True,
                    )
                    time.sleep(delay_s)
                else:
                    logger.exception("Failed to initialize SCD40 after %d attempt(s)", attempts)
        return False

    def _maybe_reinit_scd40(self):
        """
        Called from get_co2() whenever self.scd40 is None -- lets a
        startup failure (or a later one -- see get_co2()) self-heal
        without an app restart, by trying again in the background at
        most once every SCD40_REINIT_INTERVAL_S. Throttled rather than
        retried on every single get_co2() call, since each attempt
        blocks for however long the I2C transaction takes to time out
        against an unresponsive sensor, and get_co2() may be polled
        every few seconds.
        """
        if self.i2c is None:
            return
        now = time.time()
        if now - self._last_scd40_reinit_attempt < SCD40_REINIT_INTERVAL_S:
            return
        self._last_scd40_reinit_attempt = now
        logger.info("Retrying SCD40 initialization...")
        if self._init_scd40(attempts=1, delay_s=0.0):
            logger.info("SCD40 recovered and reinitialized")

    def get_co2(self):
        """
        Reads main-line SCD40 ambient CO2 level (ppm). Returns None if no
        reading is available.

        The SCD40 only produces a new sample every ~5 s, and the driver's
        .CO2 property already handles that: it pulls a fresh sample when
        one is ready and otherwise returns the cached previous one. The
        old code gated on .data_ready first, which is only True once per
        sample and is consumed by whoever reads first -- so with app.py's
        loop and control.py's loop both polling on ~5 s timers, most calls
        landed between samples and returned None (CO2 "cut off", then
        "CO2 sensor offline" on the dashboard). Reading .CO2 directly
        avoids that, and a short last-good-value fallback covers one-off
        I2C hiccups.
        """
        if self.scd40 is None:
            self._maybe_reinit_scd40()
            if self.scd40 is None:
                return None
        try:
            with self._i2c_lock:
                co2 = self.scd40.CO2  # None until the first sample arrives
            if co2 is not None:
                self._last_co2    = co2
                self._last_co2_ts = time.time()
                return co2
        except Exception:
            # NOT setting self.scd40 = None here -- a one-off read hiccup
            # on a noisy bus is common and clears on the next poll.
            logger.exception("Failed to read CO2")

        if (self._last_co2 is not None
                and time.time() - self._last_co2_ts < SCD40_MAX_STALE_S):
            return self._last_co2
        return None

    def get_heartbeat(self, egg_id):
        """
        Fetches the raw IR reflectivity value for a designated egg target.
        egg_id: integer in range [0, 7].
        Returns 0 if the id is out of range or the sensor is unavailable.
        """
        if not (0 <= egg_id < self.NUM_EGGS):
            logger.warning("get_heartbeat called with invalid egg_id=%s", egg_id)
            return 0

        sensor_instance = self.heartbeat_sensors[egg_id]
        if sensor_instance is None:
            return 0

        try:
            with self._i2c_lock:
                return sensor_instance.ir
        except Exception:
            logger.exception("Failed to read heartbeat sensor for egg #%d", egg_id)
            return 0

    # ------------------------------------------------------------------
    # Calibration
    # ------------------------------------------------------------------
    def _record_calibration_sample(self, egg_id, present, detector):
        if egg_id not in self._cal_polls:
            return
        self._cal_polls[egg_id] += 1
        if present:
            lst = self._cal_samples[egg_id]
            if len(lst) < CAL_MAX_SAMPLES:
                lst.append((detector.env_max - detector.env_min, detector.last_perfusion_index))

    def reset_heartbeat_calibration(self):
        """
        Throws away any learned calibration and returns every heartbeat
        sensor to power-on state: factory detection thresholds, saved
        calibration file deleted, detectors / beat counts / AGC cleared and
        LED current written back to its default on all mounted sensors.
        """
        _apply_thresholds(_DEFAULT_THRESHOLDS["MIN_AMPLITUDE"], _DEFAULT_THRESHOLDS["MIN_PERFUSION_INDEX"])
        try:
            os.remove(HEARTBEAT_CALIBRATION_FILE)
        except FileNotFoundError:
            pass
        except Exception:
            logger.exception("Could not delete %s", HEARTBEAT_CALIBRATION_FILE)

        for egg_id in range(self.NUM_EGGS):
            self._reset_heartbeat_state(egg_id)
            with self._heartbeat_lock:
                self._beat_counts[egg_id] = 0
            inst = self.heartbeat_sensors[egg_id]
            if inst is None:
                continue
            try:
                with self._i2c_lock:
                    inst.set_pulse_amplitude_red(RED_LED_AMPLITUDE_DEFAULT)
                    inst.set_pulse_amplitude_ir(IR_LED_AMPLITUDE_DEFAULT)
            except Exception:
                logger.exception("Failed to reset LED current for egg #%d", egg_id)
        self.calibration_status = {"state": "idle", "note": "reset to defaults"}
        logger.info("Heartbeat calibration reset to defaults")

    def calibrate_heartbeat(self, live_eggs, dead_eggs, settle_s=CAL_SETTLE_S,
                            measure_s=CAL_MEASURE_S):
        """
        Reset, then learn the beat-detection gates from eggs whose state is
        known. Blocking (~settle_s + measure_s); run it in a thread.

          live_eggs: egg ids known to have a heartbeat (e.g. [1, 4])
          dead_eggs: egg ids holding something with NO heartbeat (e.g. [2, 6])

        Every labelled egg must be physically in place. After the reset the
        AGC gets settle_s to bring each sensor to its working LED level, then
        pulse amplitude / perfusion index are sampled for measure_s. The
        gates are set at the geometric mean between the strongest dead-egg
        signal (95th percentile) and the weakest live-egg signal (25th
        percentile). If those overlap, nothing is changed and the reason is
        returned -- that means amplitude alone can't separate them.
        """
        live_eggs, dead_eggs = list(live_eggs), list(dead_eggs)
        labelled = live_eggs + dead_eggs
        if not live_eggs or not dead_eggs or len(set(labelled)) != len(labelled):
            return self._cal_fail("need at least one live and one dead egg, no overlap")
        for e in labelled:
            if not (0 <= e < self.NUM_EGGS) or self.heartbeat_sensors[e] is None:
                return self._cal_fail("egg %s has no mounted sensor" % e)

        self.reset_heartbeat_calibration()
        self.calibration_status = {"state": "settling", "seconds": settle_s}
        logger.info("Calibrating heartbeat: live=%s dead=%s", live_eggs, dead_eggs)
        if self._heartbeat_stop.wait(settle_s):
            return self._cal_fail("stopped")

        with self._cal_lock:
            self._cal_samples = {e: [] for e in labelled}
            self._cal_polls   = {e: 0 for e in labelled}
            self._cal_active  = True
        self.calibration_status = {"state": "measuring", "seconds": measure_s}
        self._heartbeat_stop.wait(measure_s)
        with self._cal_lock:
            self._cal_active = False
        time.sleep(0.1)

        stats = {}
        for e in labelled:
            samples, polls = self._cal_samples[e], self._cal_polls[e]
            if polls == 0 or len(samples) / polls < CAL_MIN_PRESENT:
                return self._cal_fail(
                    "egg %d wasn't detected as present for %.0f%% of the window -- "
                    "is it seated on its sensor?" % (e, 100 * CAL_MIN_PRESENT)
                )
            amps = [a for a, _ in samples]
            pis  = [p for _, p in samples]
            stats[e] = {
                "amp_p25": _percentile(amps, 25), "amp_p95": _percentile(amps, 95),
                "pi_p25":  _percentile(pis, 25),  "pi_p95":  _percentile(pis, 95),
            }

        live_amp = min(stats[e]["amp_p25"] for e in live_eggs)
        live_pi  = min(stats[e]["pi_p25"]  for e in live_eggs)
        dead_amp = max(stats[e]["amp_p95"] for e in dead_eggs)
        dead_pi  = max(stats[e]["pi_p95"]  for e in dead_eggs)
        result = {"per_egg": stats, "weakest_live_pi": live_pi, "strongest_dead_pi": dead_pi,
                  "weakest_live_amp": live_amp, "strongest_dead_amp": dead_amp}

        if live_pi < dead_pi * CAL_MIN_SEPARATION or live_amp < dead_amp * CAL_MIN_SEPARATION:
            self.calibration_status = {
                "state": "failed", "applied": False, **result,
                "reason": "live and dead eggs overlap in pulse amplitude -- thresholds left at defaults",
            }
            logger.warning("Heartbeat calibration inconclusive: %s", self.calibration_status)
            return self.calibration_status

        new_amp = (live_amp * dead_amp) ** 0.5
        new_pi  = (live_pi * dead_pi) ** 0.5
        _apply_thresholds(new_amp, new_pi)
        try:
            with open(HEARTBEAT_CALIBRATION_FILE, "w") as f:
                json.dump({"MIN_AMPLITUDE": new_amp, "MIN_PERFUSION_INDEX": new_pi,
                           "live_eggs": live_eggs, "dead_eggs": dead_eggs,
                           "calibrated_at": time.strftime("%Y-%m-%d %H:%M:%S")}, f, indent=2)
        except Exception:
            logger.exception("Could not save heartbeat calibration")
        self.calibration_status = {"state": "done", "applied": True,
                                   "MIN_AMPLITUDE": new_amp, "MIN_PERFUSION_INDEX": new_pi, **result}
        logger.info("Heartbeat calibration applied: MIN_AMPLITUDE=%.1f MIN_PERFUSION_INDEX=%.4f",
                    new_amp, new_pi)
        return self.calibration_status

    def _cal_fail(self, reason):
        self._cal_active = False
        self.calibration_status = {"state": "failed", "applied": False, "reason": reason}
        logger.warning("Heartbeat calibration failed: %s", reason)
        return self.calibration_status

    def get_heartbeat_bpm(self, egg_id):
        """
        Returns the current smoothed BPM estimate for an egg, or None if no
        egg is detected or not enough beats have been seen yet to be
        confident in a value.
        """
        if not (0 <= egg_id < self.NUM_EGGS):
            logger.warning("get_heartbeat_bpm called with invalid egg_id=%s", egg_id)
            return None
        with self._heartbeat_lock:
            return self._heartbeat_state[egg_id]["bpm"]

    def get_heartbeat_status(self, egg_id):
        """
        Returns the full live heartbeat state dict for one egg:
        {"present": bool, "bpm": float|None, "ir": int, "quality_ok": bool}
        """
        if not (0 <= egg_id < self.NUM_EGGS):
            logger.warning("get_heartbeat_status called with invalid egg_id=%s", egg_id)
            return None
        with self._heartbeat_lock:
            return dict(self._heartbeat_state[egg_id])

    def get_beat_counts(self):
        """
        Returns a list of length NUM_EGGS with the running total of confirmed
        heartbeats per egg. Read-only (clears nothing), so it is safe for
        multiple API clients to poll at once; a client detects a beat by
        seeing the count differ from the one it saw last time.
        """
        with self._heartbeat_lock:
            return list(self._beat_counts)

    def get_and_clear_beat_flags(self):
        """
        Returns a list of length NUM_EGGS: True for any egg that registered
        a new confirmed heartbeat since the last call, then clears all
        flags. Intended to be called once per API poll so the frontend gets
        a one-shot "a beat just happened" signal instead of a level that
        could be missed or stay stuck on.
        """
        with self._heartbeat_lock:
            flags = list(self._beat_flags)
            self._beat_flags = [False] * self.NUM_EGGS
        return flags

    def _measure_water_distance_cm(self):
        """
        Fires a single HC-SR04 ping and times the ECHO pulse to compute a
        distance in cm. Returns None on timeout (no echo -- sensor not
        wired up, out of range, or a wiring/power issue).
        """
        GPIO.output(self.TRIG_PIN, GPIO.HIGH)
        time.sleep(self.TRIGGER_PULSE_S)
        GPIO.output(self.TRIG_PIN, GPIO.LOW)

        deadline = time.time() + self.ECHO_TIMEOUT_S
        pulse_start = time.time()
        while GPIO.input(self.ECHO_PIN) == GPIO.LOW:
            pulse_start = time.time()
            if pulse_start > deadline:
                return None

        pulse_end = pulse_start
        while GPIO.input(self.ECHO_PIN) == GPIO.HIGH:
            pulse_end = time.time()
            if pulse_end > deadline:
                return None

        pulse_duration = pulse_end - pulse_start
        return (pulse_duration * self.SPEED_OF_SOUND_CM_S) / 2.0

    def _read_water_distance_cm(self):
        """
        Median of WATER_SAMPLES pings, in cm from the sensor to the water
        surface. Returns None if no ping got an echo at all. Caller holds
        _water_lock.
        """
        readings = []
        for i in range(self.WATER_SAMPLES):
            d = self._measure_water_distance_cm()
            if d is not None:
                readings.append(d)
            if i < self.WATER_SAMPLES - 1:
                time.sleep(self.WATER_PING_GAP_S)
        if not readings:
            return None
        readings.sort()
        return readings[len(readings) // 2]

    def _water_distance_to_ml(self, distance_cm):
        """
        Piecewise-linear interpolation through WATER_CALIBRATION. Distances
        past either end of the table clamp to that end's volume.
        """
        pts = sorted(self.WATER_CALIBRATION)  # ascending distance
        if distance_cm <= pts[0][0]:
            return pts[0][1]
        if distance_cm >= pts[-1][0]:
            return pts[-1][1]
        for (d0, v0), (d1, v1) in zip(pts, pts[1:]):
            if d0 <= distance_cm <= d1:
                frac = (distance_cm - d0) / (d1 - d0)
                return v0 + frac * (v1 - v0)
        return pts[-1][1]

    def get_water_ml(self):
        """
        Estimated water in the bottle in millilitres (0 to ~900), or None
        if the sensor isn't set up or got no echo. Distances inside the
        HC-SR04's blind zone read as a full bottle.
        """
        if not self._water_sensor_ready:
            return None
        try:
            with self._water_lock:
                distance_cm = self._read_water_distance_cm()
        except Exception:
            logger.exception("Failed to read HC-SR04 water level sensor")
            return None
        if distance_cm is None:
            return None
        if distance_cm < self.WATER_MIN_VALID_CM:
            return self.WATER_TANK_CAPACITY_ML
        return self._water_distance_to_ml(distance_cm)

    def get_water(self):
        """
        Reads the water level of the inverted 900 ml bottle (HC-SR04 on the
        bottle's base, looking down at the surface). Returns:
          - 0 ("LOW")  -> estimated volume <= WATER_LOW_ML
          - 2 ("FULL") -> estimated volume >= WATER_FULL_ML
          - 1 ("OK")   -> anything in between
          - None       -> pins never set up, or no echo came back (out of
                          range / not wired up / timing glitch), matching the
                          "no sensor" convention of get_temperature() etc.
        """
        ml = self.get_water_ml()
        if ml is None:
            return None
        if ml <= self.WATER_LOW_ML:
            return 0
        if ml >= self.WATER_FULL_ML:
            return 2
        return 1

    def get_water_debug(self):
        """
        Calibration helper: one fresh set of pings with everything visible --
        each raw ping (None = no echo), the median distance, the estimated ml
        and the resulting level. Served at /api/water/debug so you can read
        the real distance for an empty / half / full bottle and fill in
        WATER_CALIBRATION without a second process fighting over the GPIO pins.
        """
        if not self._water_sensor_ready:
            return {"ready": False}
        raw = []
        with self._water_lock:
            for i in range(self.WATER_SAMPLES):
                d = self._measure_water_distance_cm()
                raw.append(None if d is None else round(d, 2))
                if i < self.WATER_SAMPLES - 1:
                    time.sleep(self.WATER_PING_GAP_S)
        valid = sorted(d for d in raw if d is not None)
        distance = valid[len(valid) // 2] if valid else None
        ml = level = None
        if distance is not None:
            if distance < self.WATER_MIN_VALID_CM:
                ml = self.WATER_TANK_CAPACITY_ML
            else:
                ml = self._water_distance_to_ml(distance)
            level = "LOW" if ml <= self.WATER_LOW_ML else "FULL" if ml >= self.WATER_FULL_ML else "OK"
        return {
            "ready": True,
            "raw_pings_cm": raw,
            "distance_cm": distance,
            "estimated_ml": None if ml is None else round(ml, 1),
            "level": level,
            "calibration": self.WATER_CALIBRATION,
            "low_ml": self.WATER_LOW_ML,
            "full_ml": self.WATER_FULL_ML,
        }

    def cleanup(self):
        """Stop background threads, stop periodic measurements, and release the I2C bus cleanly."""
        self._heartbeat_stop.set()
        self._heartbeat_thread.join(timeout=2)

        self._dht_stop.set()
        self._dht_thread.join(timeout=5)
        try:
            if self.dht_sensor is not None:
                self.dht_sensor.exit()
        except Exception:
            logger.exception("Failed to release DHT22")
        try:
            GPIO.output(self.DHT22_POWER_PIN, GPIO.LOW)   # power the DHT22 down
            GPIO.cleanup(self.DHT22_POWER_PIN)
        except Exception:
            logger.exception("Failed to release DHT22 power pin")

        if self.scd40 is not None:
            try:
                self.scd40.stop_periodic_measurement()
            except Exception:
                logger.exception("Failed to stop SCD40 periodic measurement")
        if self.i2c is not None:
            try:
                self.i2c.deinit()
            except Exception:
                logger.exception("Failed to deinit I2C bus")