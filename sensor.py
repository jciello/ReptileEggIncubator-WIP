# Reads all incubator sensors. Slower or heartbeat sensors are polled on background
# threads, and the latest values are cached for the rest of the app.

import collections
import contextlib
import glob
import json
import logging
import os
import statistics
import subprocess
import threading
import time
import math

import adafruit_dht
import numpy as np
import RPi.GPIO as GPIO
import board
import busio
import adafruit_scd4x
import package_max30105
import adafruit_tca9548a


logger = logging.getLogger(__name__)

SAMPLE_RATE_SPS   = int(package_max30105.SAMPLE_RATE_HZ)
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
TARGET_DC_THRESHOLD = 20000
PRESENT_COUNTS_PER_LED_STEP = 700
MIN_PERFUSION_INDEX = 0.05

LED_RESET_AFTER_ABSENT_S = 1.0

RED_LED_AMPLITUDE_DEFAULT = 0x1F
IR_LED_AMPLITUDE_DEFAULT  = 0x1F
LED_AMPLITUDE_MIN         = 0x04
LED_AMPLITUDE_MAX         = 0xFF

AGC_TARGET_DC    = 170000
AGC_DC_DEADBAND  = 20000
AGC_STEP         = 4     
AGC_MAX_STEP     = 24
AGC_GAIN         = 0.5
AGC_INTERVAL_SEC = 1.0

HEARTBEAT_CALIBRATION_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "heartbeat_calibration.json"
)
CAL_SETTLE_S     = 60.0   
CAL_SETTLE_MAX_S = 300.0
CAL_MEASURE_S    = 30.0
CAL_MIN_PRESENT  = 0.80
CAL_MIN_SEPARATION = 1.25
CAL_MAX_SAMPLES  = 20000
CAL_MIN_SNR_THRESHOLD = 3.5

def _percentile(values, pct):
    v = sorted(values)
    return v[min(len(v) - 1, int(len(v) * pct / 100.0))]


def _agc_delta(amp, dc):
    if dc > AGC_TARGET_DC + AGC_DC_DEADBAND and amp > LED_AMPLITUDE_MIN:
        direction = -1
    elif dc < AGC_TARGET_DC - AGC_DC_DEADBAND and amp < LED_AMPLITUDE_MAX:
        direction = 1
    else:
        return 0
    ideal = amp * AGC_TARGET_DC / max(dc, 1.0)
    size = AGC_GAIN * abs(ideal - amp)
    return direction * int(round(min(max(size, AGC_STEP), AGC_MAX_STEP)))


HEARTBEAT_POLL_INTERVAL = 0.5
HEARTBEAT_SWEEP_WARN_S = 1.0

HEARTBEAT_RESCAN_INTERVAL_S = 50.0
HEARTBEAT_REMOUNT_GAP_S     = 1.0
HEARTBEAT_DROP_AFTER_S      = 5.0
HEARTBEAT_DROP_AFTER_FAILS  = 3
HEARTBEAT_MAX_RETRY_S       = 300.0
HEARTBEAT_HEALTHY_AFTER_S   = 120.0

SCD40_INIT_MAX_ATTEMPTS  = 3
SCD40_INIT_RETRY_DELAY_S = 1.0

SCD40_REINIT_INTERVAL_S = 60.0
SCD40_FAILS_BEFORE_RESET = 3
SCD40_READ_ATTEMPTS = 3
SCD40_RETRY_GAP_S   = 0.3

SCD40_AUTO_CALIBRATION = False

SCD40_CAL_MIN_RUN_S      = 180.0
SCD40_CAL_MIN_SAMPLES    = 4
SCD40_CAL_WINDOW_S       = 330.0
SCD40_CAL_MAX_SPREAD_PPM = 30
SCD40_CAL_MAX_GAP_PPM    = 500
SCD40_CAL_TARGET_RANGE   = (400, 2000)

SCD40_POLL_INTERVAL_S = 60.0
SCD40_NO_SAMPLE_RESET_S = 30.0
SCD40_EMPTY_READS_BEFORE_RESET = 3
SCD40_LOCK_TIMEOUT_S  = 5.0
SCD40_STUCK_BUS_S     = 20.0
SCD40_BUSY_RETRY_S    = 3.0
SCD40_MAX_STALE_S = 150.0

DEBUG_HEARTBEAT        = False
DEBUG_LOG_INTERVAL_SEC = 1.0


HB_FS             = float(package_max30105.SAMPLE_RATE_HZ)
HB_WINDOW_S       = 60.0
HB_MIN_FILL_S     = 30.0
HB_ANALYZE_EVERY_S = 3.0
HB_BPM_SCALE      = 1.000
HB_MIN_BPM        = 60.0
HB_MAX_BPM        = 330.0
HB_SNR_THRESHOLD  = 4.5
HB_LOCK_TOLERANCE = 0.06
HB_CONFIRM_HITS   = 3
HB_LOSE_AFTER     = 3
HB_MAX_GAP_SAMPLES = int(5 * HB_FS)

# Kalman filter on the reported BPM
HB_KF_Q            = 0.5   # how fast the true BPM may drift (BPM^2 per second)
HB_KF_R            = 9.0   # measurement variance of a window right at the SNR threshold (BPM^2)
HB_KF_RESET_SIGMAS = 3.0   # a confirmed jump bigger than this restarts the filter

_DEFAULT_THRESHOLDS = {"HB_SNR_THRESHOLD": HB_SNR_THRESHOLD}


def _apply_thresholds(hb_snr_threshold):
    global HB_SNR_THRESHOLD
    HB_SNR_THRESHOLD = float(hb_snr_threshold)


def _load_saved_calibration():
    try:
        with open(HEARTBEAT_CALIBRATION_FILE, "r") as f:
            data = json.load(f)
        if "HB_SNR_THRESHOLD" not in data:
            logger.info("Ignoring %s: it was saved by an older version and holds no HB_SNR_THRESHOLD; "
                        "re-run the heartbeat calibration", HEARTBEAT_CALIBRATION_FILE)
            return
        _apply_thresholds(data["HB_SNR_THRESHOLD"])
        logger.info("Loaded heartbeat calibration: HB_SNR_THRESHOLD=%.2f", HB_SNR_THRESHOLD)
    except FileNotFoundError:
        pass
    except Exception:
        logger.exception("Ignoring unreadable %s", HEARTBEAT_CALIBRATION_FILE)



# Produces the reported BPM. Looks for a dominant frequency in a window of up to
# 60 s of IR samples, which can pick out pulses too weak to see beat by beat.
class SpectralHeartbeatDetector:
    def __init__(self):
        self.reset()

    def reset(self):
        self.buf = collections.deque(maxlen=int(HB_WINDOW_S * HB_FS))
        self.since = 0
        self.cand = None
        self.hits = 0
        self.misses = 0
        self.bpm = None
        self.bpm_var = 0.0
        self.snr = 0.0
        self.peak_bpm = None
        self.phase = 0.0
        self.last_t = None
        self.last_read = None
        self.poll_dt = None
        self.overflows = 0
        self.analyses = 0
        self.filled = 0
        self.received = 0

    def clear_buffer(self):
        self.buf.clear()
        self.since = 0

    def add(self, samples):
        self.buf.extend(samples)
        self.since += len(samples)

    # Adds new samples. If the sensor's FIFO overflowed, short gaps are filled by
    # interpolation so the whole window is not thrown away.
    def feed(self, samples, t_read, overflowed):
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
            elif self.buf and lost > HB_MAX_GAP_SAMPLES:
                self.clear_buffer()
        self.last_read = t_read
        self.received += len(samples)
        self.add(samples)

    def due(self):
        return (len(self.buf) >= HB_MIN_FILL_S * HB_FS
                and self.since >= HB_ANALYZE_EVERY_S * HB_FS)

    # Removes the slow baseline, runs an FFT and takes the strongest peak in the BPM
    # range. SNR = peak height / median height. A BPM is reported only after several
    # windows agree, and dropped after several weak ones.
    def analyze(self):
        dt = self.since / HB_FS
        self.since = 0
        if self.bpm is not None:
            self.bpm_var += HB_KF_Q * dt   # predict: less certain as time passes
        self.analyses += 1
        x = np.asarray(self.buf, dtype=float)
        k = int(HB_FS)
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
                self._kalman_update(self.peak_bpm)
        else:
            self.hits = 0
            self.misses += 1
            if self.misses >= HB_LOSE_AFTER:
                self.bpm = None
                self.cand = None

    # One-dimensional Kalman update. Stronger peaks (higher SNR) get a smaller
    # measurement variance, so they move the estimate more.
    def _kalman_update(self, z):
        r = HB_KF_R * (HB_SNR_THRESHOLD / self.snr) ** 2
        if self.bpm is not None:
            error = z - self.bpm
            s = self.bpm_var + r
            if error * error <= HB_KF_RESET_SIGMAS ** 2 * s:
                gain = self.bpm_var / s
                self.bpm += gain * error
                self.bpm_var *= 1.0 - gain
                return
        self.bpm = z
        self.bpm_var = r

    def advance(self, now):
        beats = 0
        if self.bpm and self.last_t is not None:
            self.phase += (now - self.last_t) * self.bpm / 60.0
            beats = int(self.phase)
            self.phase -= beats
        self.last_t = now
        return beats


# Filters the raw IR signal and detects individual peaks. The heartbeat loop uses it
# for egg presence, DC level and signal strength; its own BPM is not used.
class PulseDetector:

    def __init__(self):
        self.reset()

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


# First come, first served lock for the I2C bus, so the fast heartbeat loop
# cannot starve the slower CO2 reader.
class _FairLock:

    def __init__(self, on_release=None):
        self._on_release = on_release
        self._cond = threading.Condition(threading.Lock())
        self._queue = collections.deque()
        self._busy = False
        self._holder = None
        self._held_since = 0.0

    def acquire(self, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        ticket = object()
        with self._cond:
            self._queue.append(ticket)
            while self._busy or self._queue[0] is not ticket:
                remaining = None if deadline is None else deadline - time.monotonic()
                if remaining is not None and remaining <= 0:
                    self._queue.remove(ticket)
                    self._cond.notify_all()
                    return False
                self._cond.wait(remaining)
            self._queue.popleft()
            self._busy = True
            self._holder = threading.current_thread().name
            self._held_since = time.monotonic()
            return True

    def release(self):
        if self._on_release is not None:
            try:
                self._on_release()
            except Exception:
                pass
        with self._cond:
            self._busy = False
            self._holder = None
            self._cond.notify_all()

    def held_for(self):
        with self._cond:
            return time.monotonic() - self._held_since if self._busy else 0.0

    def describe_holder(self):
        with self._cond:
            if not self._busy:
                return "nobody"
            return "%s for %.1f s" % (self._holder, time.monotonic() - self._held_since)

    def __enter__(self):
        self.acquire()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.release()
        return False


class Sensor:

    NUM_EGGS = 8
    ONE_WIRE_BASE_DIR = "/sys/bus/w1/devices/"

    TRIG_PIN = 23
    ECHO_PIN = 24

    SPEED_OF_SOUND_CM_S = 34300.0
    ECHO_TIMEOUT_S       = 0.03
    TRIGGER_PULSE_S      = 0.00001

    WATER_TANK_CAPACITY_ML = 900.0

    WATER_CALIBRATION = [
        (3.6,  900.0),
        (10.0,   0.0),
    ]

    WATER_LOW_CM  = 10.0
    WATER_FULL_ML = 850.0

    WATER_SAMPLES    = 5
    WATER_PING_GAP_S = 0.07

    WATER_MIN_VALID_CM = 2.0

    def __init__(self):
        _load_saved_calibration()
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        self._dht_lock      = threading.Lock()
        self._onewire_lock  = threading.Lock()
        self._onewire_fail_since = None
        self._last_onewire_reset = float("-inf")
        self._water_lock    = threading.Lock()
        self._water_cache_lock    = threading.Lock()
        self._last_water_distance = None
        self._last_water_ts       = float("-inf")
        self._water_first         = threading.Event()
        self._water_stop          = threading.Event()
        self._water_thread        = None
        self._temp_cache_lock = threading.Lock()
        self._last_temp       = None
        self._last_temp_ts    = float("-inf")
        self._onewire_first   = threading.Event()
        self._onewire_stop    = threading.Event()

        GPIO.setup(self.DHT22_POWER_PIN, GPIO.OUT, initial=GPIO.HIGH)
        time.sleep(self.DHT_POWER_ON_SETTLE_S)
        try:
            self.dht_sensor = adafruit_dht.DHT22(self.DHT22_PIN, use_pulseio=False)
        except Exception:
            logger.exception("DHT22 initialization failed -- humidity unavailable until it recovers")
            self.dht_sensor = None
        self._dht_cache_lock    = threading.Lock()
        self._last_humidity     = None
        self._last_humidity_ts  = float("-inf")
        self._dht_consecutive_fails   = 0
        self._last_dht_err_log_ts     = float("-inf")
        self._last_dht_power_cycle_ts = float("-inf")
        self._dht_stop   = threading.Event()
        self._dht_thread = threading.Thread(target=self._dht_loop, daemon=True)
        self._dht_thread.start()

        self._load_onewire_kernel_modules()
        self._check_onewire_devices()
        self._onewire_thread = threading.Thread(target=self._onewire_loop, name="onewire-loop", daemon=True)
        self._onewire_thread.start()

        self._i2c_lock = _FairLock(on_release=self._heal_bus_lock)
        self._last_bus_heal_log = float("-inf")

        self.i2c = None
        self.scd40 = None
        self._last_co2    = None
        self._last_co2_ts = float("-inf")
        self._co2_history = collections.deque(maxlen=16)
        self._co2_cal_guard   = threading.Lock()
        self._co2_cal_request = None
        self._co2_cal_done    = threading.Event()
        self._co2_cal_result  = None
        self._scd40_read_fails = 0
        self._last_scd40_lock_warn = float("-inf")
        self._last_scd40_hang_warn = float("-inf")
        self._scd40_last_cycle = time.monotonic()
        self._scd40_init_ts = time.monotonic()
        self._scd40_not_ready_since = None
        self._scd40_empty_reads = 0
        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
        except Exception:
            logger.exception("Failed to initialize I2C bus")
            self.i2c = None

        if self.i2c is not None:
            self._init_scd40(attempts=SCD40_INIT_MAX_ATTEMPTS, delay_s=SCD40_INIT_RETRY_DELAY_S)
        self._last_scd40_reinit_attempt = time.monotonic()

        self.heartbeat_sensors = [None] * self.NUM_EGGS
        self._mux = None
        if self.i2c is not None:
            self._setup_multiplexed_heartbeats()
        else:
            logger.warning("Skipping heartbeat sensor setup: no I2C bus available")

        self._pulse_detectors = [PulseDetector() for _ in range(self.NUM_EGGS)]
        self._spectral = [SpectralHeartbeatDetector() for _ in range(self.NUM_EGGS)]
        self._heartbeat_lock = threading.Lock()
        self._heartbeat_state = {
            egg_id: {"present": False, "bpm": None, "ir": 0, "quality_ok": False,
                     "snr": 0.0, "peak_bpm": None, "buf_s": 0.0,
                     "poll_hz": None, "overflows": 0, "gap_filled_pct": 0.0}
            for egg_id in range(self.NUM_EGGS)
        }
        self._beat_flags = [False] * self.NUM_EGGS
        self._beat_counts = [0] * self.NUM_EGGS

        self._ir_amps  = [IR_LED_AMPLITUDE_DEFAULT  for _ in range(self.NUM_EGGS)]
        self._red_amps = [RED_LED_AMPLITUDE_DEFAULT for _ in range(self.NUM_EGGS)]
        self._last_agc = [float("-inf") for _ in range(self.NUM_EGGS)]
        self._hb_absent_since = [None for _ in range(self.NUM_EGGS)]
        self._last_debug_log = [float("-inf") for _ in range(self.NUM_EGGS)]

        self._hb_last_ok     = [time.monotonic() for _ in range(self.NUM_EGGS)]
        self._hb_fail_logged = [False for _ in range(self.NUM_EGGS)]
        self._hb_fail_streak = [0 for _ in range(self.NUM_EGGS)]
        self._hb_drop_count  = [0 for _ in range(self.NUM_EGGS)]
        self._hb_retry_after = [0.0 for _ in range(self.NUM_EGGS)]
        self._hb_mounted_at  = [time.monotonic() for _ in range(self.NUM_EGGS)]
        self._last_hb_rescan = time.monotonic()
        self._last_sweep_warn = float("-inf")

        self._cal_active  = False
        self._cal_samples = {}
        self._cal_polls   = {}
        self._cal_present = {}
        self._cal_last_analysis = {}
        self._cal_lock    = threading.Lock()
        self._cal_start_lock = threading.Lock()
        self.calibration_status = {"state": "idle"}

        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True
        )
        self._heartbeat_thread.start()

        self._scd40_stop = threading.Event()
        self._scd40_thread = threading.Thread(target=self._scd40_loop, name="scd40-loop", daemon=True)
        self._scd40_thread.start()

        self._water_sensor_ready = False
        try:
            GPIO.setup(self.TRIG_PIN, GPIO.OUT)
            GPIO.setup(self.ECHO_PIN, GPIO.IN)
            GPIO.output(self.TRIG_PIN, GPIO.LOW)
            time.sleep(0.05)
            self._water_sensor_ready = True
            self._water_thread = threading.Thread(target=self._water_loop, name="water-loop", daemon=True)
            self._water_thread.start()
        except Exception:
            logger.exception(
                "Failed to set up HC-SR04 water level sensor on GPIO%d/GPIO%d",
                self.TRIG_PIN, self.ECHO_PIN,
            )

    def _load_onewire_kernel_modules(self):
        for module in ("w1-gpio", "w1-therm"):
            try:
                subprocess.run(
                    ["sudo", "-n", "modprobe", module], check=True, capture_output=True, timeout=10
                )
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError):
                logger.exception("Failed to load kernel module: %s", module)

    def _check_onewire_devices(self):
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

    # A failed multiplexer write can leave the library's bus lock stuck, which would
    # freeze all I2C devices. This detects that and releases it.
    def _heal_bus_lock(self):
        i2c = getattr(self, "i2c", None)
        if i2c is None:
            return False
        try:
            if i2c.try_lock():
                i2c.unlock()
                return False
            i2c.unlock()
        except Exception:
            return False
        now = time.monotonic()
        if now - self._last_bus_heal_log >= 30:
            self._last_bus_heal_log = now
            logger.warning("A failed I2C transaction left the bus lock set -- released it")
        return True

    def _mux_deselect_all(self):
        if self.i2c is None or self._mux is None:
            return
        try:
            for _ in range(100):
                if self.i2c.try_lock():
                    break
            else:
                return
            try:
                self.i2c.writeto(0x70, bytes([0x00]))
            finally:
                self.i2c.unlock()
        except Exception:
            pass

    def _get_mux(self, quiet=False):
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

    def _sleep_off_bus(self, seconds):
        self._i2c_lock.release()
        try:
            time.sleep(seconds)
        finally:
            self._i2c_lock.acquire()

    def _try_mount_heartbeat(self, egg_id, quiet=False):
        mux = self._get_mux(quiet=quiet)
        if mux is None:
            return None
        try:
            sensor_instance = package_max30105.MAX30105(mux[egg_id])
            sensor_instance.setup(sleep=self._sleep_off_bus)
            sensor_instance.set_led_mode(2)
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
        with self._i2c_lock:
            if self._get_mux() is None:
                return
            for egg_id in range(self.NUM_EGGS):
                sensor_instance = self._try_mount_heartbeat(egg_id)
                if sensor_instance is not None:
                    self.heartbeat_sensors[egg_id] = sensor_instance
                    logger.info("Mounted heartbeat sensor for egg #%d", egg_id)

    def _reset_heartbeat_state(self, egg_id):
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
        if self.i2c is None:
            return False
        for egg_id in range(self.NUM_EGGS):
            if self._heartbeat_stop.is_set():
                return False
            if self.heartbeat_sensors[egg_id] is not None:
                continue
            if time.monotonic() < self._hb_retry_after[egg_id]:
                continue
            with self._i2c_lock:
                sensor_instance = self._try_mount_heartbeat(egg_id, quiet=True)
                if sensor_instance is None:
                    self._mux_deselect_all()
            if sensor_instance is None:
                continue
            self._reset_heartbeat_state(egg_id)
            self._hb_last_ok[egg_id]     = time.monotonic()
            self._hb_mounted_at[egg_id]  = time.monotonic()
            self._hb_fail_streak[egg_id] = 0
            self._hb_fail_logged[egg_id] = False
            self.heartbeat_sensors[egg_id] = sensor_instance
            logger.info("Heartbeat sensor for egg #%d connected", egg_id)
            return True
        return False

    # For each egg: drain the FIFO, check presence, update the BPM and adjust LED
    # brightness (automatic gain control). Sensors that keep failing are unmounted and
    # retried later.
    def _heartbeat_loop(self):
        next_poll = time.monotonic()
        while not self._heartbeat_stop.is_set():
            now = time.monotonic()
            sweep_start = now

            if now - self._last_hb_rescan >= HEARTBEAT_RESCAN_INTERVAL_S:
                self._last_hb_rescan = now
                try:
                    if self._rescan_heartbeat_sensors():
                        self._last_hb_rescan = time.monotonic() - HEARTBEAT_RESCAN_INTERVAL_S + HEARTBEAT_REMOUNT_GAP_S
                except Exception:
                    logger.exception("Heartbeat rescan failed -- will retry")

            for egg_id, sensor_instance in enumerate(self.heartbeat_sensors):
                if sensor_instance is None:
                    continue

                now = time.monotonic()
                try:
                    with self._i2c_lock:
                        samples, overflowed = sensor_instance.read_fifo()
                    t_read = time.monotonic()
                except Exception as exc:
                    self._hb_fail_streak[egg_id] += 1
                    if not self._hb_fail_logged[egg_id]:
                        self._hb_fail_logged[egg_id] = True
                        logger.warning(
                            "Heartbeat sensor read failed for egg #%d: %s", egg_id, exc
                        )
                    with self._i2c_lock:
                        self._mux_deselect_all()
                    if (self._hb_fail_streak[egg_id] >= HEARTBEAT_DROP_AFTER_FAILS
                            or now - self._hb_last_ok[egg_id] >= HEARTBEAT_DROP_AFTER_S):
                        self._hb_drop_count[egg_id] += 1
                        retry_s = min(HEARTBEAT_MAX_RETRY_S,
                                      HEARTBEAT_RESCAN_INTERVAL_S * 2 ** (self._hb_drop_count[egg_id] - 1))
                        self._hb_retry_after[egg_id] = time.monotonic() + retry_s
                        logger.error(
                            "Heartbeat sensor for egg #%d stopped responding (%d failed reads) -- "
                            "unmounting it; will look for it again in %.0f s", egg_id,
                            self._hb_fail_streak[egg_id], retry_s
                        )
                        self.heartbeat_sensors[egg_id] = None
                        self._hb_fail_logged[egg_id] = False
                        self._hb_fail_streak[egg_id] = 0
                        self._reset_heartbeat_state(egg_id)
                    continue
                now = t_read
                self._hb_last_ok[egg_id] = now
                self._hb_fail_streak[egg_id] = 0
                if now - self._hb_mounted_at[egg_id] >= HEARTBEAT_HEALTHY_AFTER_S:
                    self._hb_drop_count[egg_id] = 0
                if self._hb_fail_logged[egg_id]:
                    self._hb_fail_logged[egg_id] = False
                    logger.info("Heartbeat sensor for egg #%d is responding again", egg_id)

                try:
                    if not samples:
                        continue
                    ir_raw = samples[-1]
                    if ir_raw == 0:
                        continue

                    detector = self._pulse_detectors[egg_id]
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
                        spec.last_t = None
                        gone_since = self._hb_absent_since[egg_id]
                        if gone_since is not None and now - gone_since >= LED_RESET_AFTER_ABSENT_S:
                            spec.reset()

                    if self._cal_active:
                        self._record_calibration_sample(egg_id, present, spec)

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
                        logger.debug(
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

                    if (
                        now - self._last_agc[egg_id] >= AGC_INTERVAL_SEC
                        and detector.dc is not None
                    ):
                        self._last_agc[egg_id] = now
                        dc = detector.dc
                        delta = _agc_delta(self._ir_amps[egg_id], dc)
                        changed = delta != 0
                        if changed:
                            self._ir_amps[egg_id] = min(LED_AMPLITUDE_MAX, max(LED_AMPLITUDE_MIN, self._ir_amps[egg_id] + delta))
                            self._red_amps[egg_id] = min(LED_AMPLITUDE_MAX, max(LED_AMPLITUDE_MIN, self._red_amps[egg_id] + delta))
                            spec.clear_buffer()
                            try:
                                with self._i2c_lock:
                                    sensor_instance.set_pulse_amplitude_red(
                                        self._red_amps[egg_id]
                                    )
                                    sensor_instance.set_pulse_amplitude_ir(
                                        self._ir_amps[egg_id]
                                    )
                            except AttributeError:
                                pass
                            except Exception:
                                logger.exception(
                                    "Failed to update LED amplitude for egg #%d", egg_id
                                )
                except Exception:
                    logger.exception(
                        "Unexpected error processing egg #%d this cycle -- skipping",
                        egg_id,
                    )

            sweep_s = time.monotonic() - sweep_start
            if sweep_s > HEARTBEAT_SWEEP_WARN_S and time.monotonic() - self._last_sweep_warn >= 60:
                self._last_sweep_warn = time.monotonic()
                logger.warning(
                    "Heartbeat sweep took %.2f s (> %.1f s): the 1.28 s FIFO may overflow -- check the I2C bus",
                    sweep_s, HEARTBEAT_SWEEP_WARN_S,
                )
            next_poll += HEARTBEAT_POLL_INTERVAL
            delay = next_poll - time.monotonic()
            if delay < 0:
                next_poll = time.monotonic()
                delay = 0.0
            self._heartbeat_stop.wait(delay)

    DHT22_PIN = board.D27

    DHT22_POWER_PIN = 6

    DHT_POLL_INTERVAL_S = 30
    DHT_MAX_STALE_S = 200
    DHT_FAILS_BEFORE_POWER_CYCLE = 3
    DHT_READ_ATTEMPTS = 5
    DHT_RETRY_GAP_S   = 2.5
    DHT_POWER_OFF_S = 2.0
    DHT_POWER_ON_SETTLE_S = 2.0
    DHT_POWER_CYCLE_MIN_INTERVAL_S = 60

    # Restarts a stuck DHT22 by switching its power off and on (rate limited).
    def _power_cycle_dht(self):
        now = time.monotonic()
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
        for attempt in range(self.DHT_READ_ATTEMPTS):
            if self._dht_stop.is_set():
                return None
            try:
                with self._dht_lock:
                    if self.dht_sensor is None:
                        return None
                    with self._quiet_onewire():
                        humidity = self.dht_sensor.humidity
                if humidity is not None:
                    return humidity
            except RuntimeError as exc:
                if (attempt == self.DHT_READ_ATTEMPTS - 1
                        and time.monotonic() - self._last_dht_err_log_ts >= 30):
                    self._last_dht_err_log_ts = time.monotonic()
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
        while not self._dht_stop.is_set():
            humidity = self._read_dht_once()
            if humidity is not None:
                if self._dht_consecutive_fails >= self.DHT_FAILS_BEFORE_POWER_CYCLE:
                    logger.info("DHT22 is reading again")
                self._dht_consecutive_fails = 0
                with self._dht_cache_lock:
                    self._last_humidity    = humidity
                    self._last_humidity_ts = time.monotonic()
            else:
                self._dht_consecutive_fails += 1
                if self._dht_consecutive_fails >= self.DHT_FAILS_BEFORE_POWER_CYCLE:
                    self._power_cycle_dht()
            self._dht_stop.wait(self.DHT_POLL_INTERVAL_S)

    def get_humidity(self):
        with self._dht_cache_lock:
            if (self._last_humidity is not None
                    and time.monotonic() - self._last_humidity_ts < self.DHT_MAX_STALE_S):
                return self._last_humidity
        return None

    ONEWIRE_READ_ATTEMPTS = 3
    ONEWIRE_RETRY_GAP_S = 0.2
    ONEWIRE_POWER_ON_RESET_C = 85.0
    ONEWIRE_VALID_MIN_C = -40.0
    ONEWIRE_VALID_MAX_C = 80.0
    ONEWIRE_FAIL_S_BEFORE_RESET = 30.0
    ONEWIRE_RESET_INTERVAL_S    = 120.0

    ONEWIRE_POLL_INTERVAL_S      = 0.1
    ONEWIRE_FAIL_POLL_INTERVAL_S = 1.0
    ONEWIRE_MAX_STALE_S = 5.0

    def get_temperature(self):
        if self._last_temp_ts == float("-inf"):
            self._onewire_first.wait(timeout=4.0)
        with self._temp_cache_lock:
            if (self._last_temp is not None
                    and time.monotonic() - self._last_temp_ts < self.ONEWIRE_MAX_STALE_S):
                return self._last_temp
        return None

    def _onewire_loop(self):
        while not self._onewire_stop.is_set():
            try:
                temp = self._read_onewire()
            except Exception:
                logger.exception("DS18B20 poll failed")
                temp = None
            now = time.monotonic()
            if temp is not None:
                if self._onewire_fail_since is not None:
                    logger.info("DS18B20 is reading again")
                self._onewire_fail_since = None
                with self._temp_cache_lock:
                    self._last_temp = temp
                    self._last_temp_ts = now
            else:
                if self._onewire_fail_since is None:
                    self._onewire_fail_since = now
                elif (now - self._onewire_fail_since >= self.ONEWIRE_FAIL_S_BEFORE_RESET
                        and now - self._last_onewire_reset >= self.ONEWIRE_RESET_INTERVAL_S):
                    try:
                        self._reset_onewire(now - self._onewire_fail_since)
                    except Exception:
                        logger.exception("DS18B20 1-Wire reset failed")
            self._onewire_first.set()
            self._onewire_stop.wait(self.ONEWIRE_POLL_INTERVAL_S if temp is not None
                                    else self.ONEWIRE_FAIL_POLL_INTERVAL_S)

    def _reset_onewire(self, down_for_s):
        self._last_onewire_reset = time.monotonic()
        logger.warning("DS18B20: no valid reading for %.0f s -- reloading 1-Wire kernel modules",
                       down_for_s)
        with self._onewire_lock:
            for module in ("w1-therm", "w1-gpio"):
                subprocess.run(["sudo", "-n", "modprobe", "-r", module], capture_output=True, timeout=10)
            time.sleep(1.0)
            self._load_onewire_kernel_modules()

    def _read_onewire(self):
        for attempt in range(self.ONEWIRE_READ_ATTEMPTS):
            try:
                with self._onewire_lock:
                    device_folders = glob.glob(self.ONE_WIRE_BASE_DIR + "28*")
                    if not device_folders:
                        return None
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
        for attempt in range(1, attempts + 1):
            try:
                with self._i2c_lock:
                    self.scd40 = adafruit_scd4x.SCD4X(self.i2c)
                    self.scd40.self_calibration_enabled = SCD40_AUTO_CALIBRATION
                    self.scd40.start_periodic_measurement()
                self._scd40_init_ts = time.monotonic()
                logger.info("SCD40 automatic self-calibration is %s", "ON" if SCD40_AUTO_CALIBRATION else "OFF")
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
        if self.i2c is None:
            return
        now = time.monotonic()
        if now - self._last_scd40_reinit_attempt < SCD40_REINIT_INTERVAL_S:
            return
        self._last_scd40_reinit_attempt = now
        logger.info("Retrying SCD40 initialization...")
        if self._init_scd40(attempts=1, delay_s=0.0):
            logger.info("SCD40 recovered and reinitialized")

    def _scd40_bump_empty(self):
        self._scd40_empty_reads += 1
        return self._scd40_empty_reads

    def _read_co2_once(self):
        if self.scd40 is None:
            self._maybe_reinit_scd40()
            if self.scd40 is None:
                return True

        co2, last_exc = None, None
        for attempt in range(1, SCD40_READ_ATTEMPTS + 1):
            if not self._i2c_lock.acquire(timeout=SCD40_LOCK_TIMEOUT_S):
                now = time.monotonic()
                if now - self._last_scd40_lock_warn >= 60:
                    self._last_scd40_lock_warn = now
                    logger.warning("SCD40: the I2C bus was busy for %.0f s (held by %s) -- will retry in %.0f s",
                                   SCD40_LOCK_TIMEOUT_S, self._i2c_lock.describe_holder(), SCD40_BUSY_RETRY_S)
                if self._i2c_lock.held_for() > SCD40_STUCK_BUS_S:
                    logger.error("I2C bus held for %.0f s (%s) -- forcing the stuck bus lock free",
                                 self._i2c_lock.held_for(), self._i2c_lock.describe_holder())
                    self._heal_bus_lock()
                return False
            try:
                try:
                    self._mux_deselect_all()
                    co2 = self.scd40.CO2 if self.scd40.data_ready else None
                    last_exc = None
                finally:
                    self._i2c_lock.release()
            except Exception as exc:
                last_exc = exc
                if attempt < SCD40_READ_ATTEMPTS:
                    time.sleep(SCD40_RETRY_GAP_S)
                continue
            break

        if last_exc is not None:
            self._scd40_read_fails += 1
            self._scd40_not_ready_since = None
            cause = " (%s)" % last_exc.__cause__ if last_exc.__cause__ else ""
            logger.warning("SCD40 read failed after %d tries (%d/%d): %s%s",
                           SCD40_READ_ATTEMPTS, self._scd40_read_fails, SCD40_FAILS_BEFORE_RESET, last_exc, cause)
            if self._scd40_read_fails >= SCD40_FAILS_BEFORE_RESET:
                logger.warning("SCD40 stopped responding -- resetting it")
                self.scd40 = None
                self._scd40_read_fails = 0
                self._last_scd40_reinit_attempt = float("-inf")
                self._maybe_reinit_scd40()
            return True

        self._scd40_read_fails = 0
        now = time.monotonic()
        if co2 is not None:
            self._last_co2    = co2
            self._last_co2_ts = now
            self._co2_history.append((now, co2))
            self._scd40_not_ready_since = None
            self._scd40_empty_reads = 0
        elif self._scd40_not_ready_since is None:
            self._scd40_not_ready_since = now
            self._scd40_empty_reads = 1
            logger.info("SCD40 answered but had no new sample (%.1f s after it was started)",
                        now - self._scd40_init_ts)
        elif self._scd40_bump_empty() < SCD40_EMPTY_READS_BEFORE_RESET:
            pass
        elif now - self._scd40_not_ready_since > SCD40_NO_SAMPLE_RESET_S:
            logger.warning("SCD40 has produced no new sample for %.0f s -- restarting it", SCD40_NO_SAMPLE_RESET_S)
            self.scd40 = None
            self._scd40_not_ready_since = None
            self._scd40_empty_reads = 0
            self._last_scd40_reinit_attempt = float("-inf")
            self._maybe_reinit_scd40()
        return True

    def _scd40_loop(self):
        while not self._scd40_stop.is_set():
            if self._co2_cal_request is not None:
                self._run_co2_calibration()
            bus_free = True
            try:
                bus_free = self._read_co2_once() is not False
            except Exception:
                logger.exception("SCD40 poll failed")
            self._scd40_last_cycle = time.monotonic()
            first_sample_pending = self._last_co2_ts < self._scd40_init_ts
            if not bus_free:
                wait_s = SCD40_BUSY_RETRY_S
            elif first_sample_pending:
                wait_s = 6.0
            else:
                wait_s = SCD40_POLL_INTERVAL_S
            deadline = time.monotonic() + wait_s
            while not self._scd40_stop.is_set() and self._co2_cal_request is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._scd40_stop.wait(min(1.0, remaining))

    def _co2_cal_precheck(self, target_ppm=None):
        now = time.monotonic()
        values = [v for t, v in list(self._co2_history)
                  if now - t <= SCD40_CAL_WINDOW_S and t >= self._scd40_init_ts]
        stats = {
            "measuring_s": round(now - self._scd40_init_ts) if self.scd40 is not None else 0,
            "samples": len(values),
            "mean_ppm": round(statistics.mean(values)) if values else None,
            "spread_ppm": (max(values) - min(values)) if values else None,
        }
        if self.scd40 is None:
            return False, "the SCD40 is not initialised (see the log)", stats
        if now - self._scd40_init_ts < SCD40_CAL_MIN_RUN_S:
            return False, ("the SCD40 has only been measuring for %d s; it needs at least %d s in the reference air"
                           % (stats["measuring_s"], SCD40_CAL_MIN_RUN_S)), stats
        if len(values) < SCD40_CAL_MIN_SAMPLES:
            return False, ("only %d fresh readings in the last %d s, need %d (one arrives every %d s)"
                           % (len(values), SCD40_CAL_WINDOW_S, SCD40_CAL_MIN_SAMPLES, SCD40_POLL_INTERVAL_S)), stats
        if stats["spread_ppm"] > SCD40_CAL_MAX_SPREAD_PPM:
            return False, ("the readings are still moving (%d ppm apart); wait until they settle within %d ppm"
                           % (stats["spread_ppm"], SCD40_CAL_MAX_SPREAD_PPM)), stats
        if target_ppm is not None and abs(stats["mean_ppm"] - target_ppm) > SCD40_CAL_MAX_GAP_PPM:
            return False, ("the sensor reads about %d ppm, which is more than %d ppm from the %d ppm you gave; "
                           "check the reference value and that both are in the same air"
                           % (stats["mean_ppm"], SCD40_CAL_MAX_GAP_PPM, target_ppm)), stats
        return True, "ready", stats

    def co2_calibration_status(self):
        ok, reason, stats = self._co2_cal_precheck()
        status = {"ready": ok, "reason": reason, "last": self._co2_cal_result}
        status.update(stats)
        return status

    def calibrate_co2(self, target_ppm, wait_s=30.0):
        if isinstance(target_ppm, float) and target_ppm.is_integer():
            target_ppm = int(target_ppm)
        if isinstance(target_ppm, bool) or not isinstance(target_ppm, int):
            raise ValueError("ppm must be a whole number")
        lo, hi = SCD40_CAL_TARGET_RANGE
        if not lo <= target_ppm <= hi:
            raise ValueError("ppm must be between %d and %d" % (lo, hi))
        with self._co2_cal_guard:
            ok, reason, stats = self._co2_cal_precheck(target_ppm)
            if not ok:
                return False, "Not calibrated: " + reason
            self._co2_cal_result = None
            self._co2_cal_done.clear()
            self._co2_cal_request = (target_ppm, stats["mean_ppm"])
            if not self._co2_cal_done.wait(wait_s):
                self._co2_cal_request = None
                return False, "Timed out waiting for the SCD40 thread (it may be busy); try again"
            result = self._co2_cal_result or {}
            return bool(result.get("ok")), result.get("message", "unknown result")

    def _run_co2_calibration(self):
        request, self._co2_cal_request = self._co2_cal_request, None
        if request is None:
            return
        target, before = request
        result = {"ok": False, "target_ppm": target, "before_ppm": before, "at": time.time(), "message": ""}
        try:
            if self.scd40 is None:
                raise RuntimeError("the SCD40 is not initialised")
            if not self._i2c_lock.acquire(timeout=SCD40_LOCK_TIMEOUT_S):
                raise RuntimeError("the I2C bus was busy; try again")
            restart_failed = False
            try:
                self._mux_deselect_all()
                self.scd40.stop_periodic_measurement()
                time.sleep(0.5)
                try:
                    self.scd40.force_calibration(target)
                finally:
                    try:
                        self.scd40.start_periodic_measurement()
                    except Exception:
                        restart_failed = True
                        logger.exception("SCD40 could not be restarted after calibration")
            finally:
                self._i2c_lock.release()
            if restart_failed:
                self.scd40 = None
                self._last_scd40_reinit_attempt = float("-inf")
            self._scd40_init_ts = time.monotonic()
            self._scd40_not_ready_since = None
            self._scd40_empty_reads = 0
            self._co2_history.clear()
            result["ok"] = True
            result["message"] = ("Calibrated: the sensor read about %d ppm and is now set to %d ppm (shift %+d ppm). "
                                 "CO2 readings resume within about 10 s." % (before, target, target - before))
            logger.info("SCD40 forced recalibration: read ~%d ppm, set to %d ppm (shift %+d ppm)", before, target, target - before)
        except Exception as exc:
            result["message"] = "Calibration failed: %s" % exc
            logger.warning("SCD40 forced recalibration failed: %s", exc)
        finally:
            self._co2_cal_result = result
            self._co2_cal_done.set()

    def get_co2(self):
        now = time.monotonic()
        if self._last_co2 is not None and now - self._last_co2_ts < SCD40_MAX_STALE_S:
            return int(254.82 * math.exp(0.0011 * self._last_co2))
        if now - self._scd40_last_cycle > SCD40_POLL_INTERVAL_S + 30 and now - self._last_scd40_hang_warn >= 60:
            self._last_scd40_hang_warn = now
            logger.error("SCD40 reader thread has not finished a read in %.0f s -- an I2C call is probably hung "
                         "(check the SCD40/I2C wiring and power)", now - self._scd40_last_cycle)
        return None

    def get_heartbeat(self, egg_id):
        if not (0 <= egg_id < self.NUM_EGGS):
            logger.warning("get_heartbeat called with invalid egg_id=%s", egg_id)
            return 0
        if self.heartbeat_sensors[egg_id] is None:
            return 0
        with self._heartbeat_lock:
            return self._heartbeat_state[egg_id]["ir"]

    def _record_calibration_sample(self, egg_id, present, spec):
        with self._cal_lock:
            if not self._cal_active or egg_id not in self._cal_polls:
                return
            self._cal_polls[egg_id] += 1
            if present:
                self._cal_present[egg_id] += 1
                lst = self._cal_samples[egg_id]
                if spec.analyses > 0 and spec.analyses != self._cal_last_analysis.get(egg_id) \
                        and len(lst) < CAL_MAX_SAMPLES:
                    self._cal_last_analysis[egg_id] = spec.analyses
                    lst.append(spec.snr)

    def _reset_all_heartbeats(self, reset_beat_counts=False):
        for egg_id in range(self.NUM_EGGS):
            self._reset_heartbeat_state(egg_id)
            if reset_beat_counts:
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

    def reset_heartbeat_calibration(self):
        _apply_thresholds(_DEFAULT_THRESHOLDS["HB_SNR_THRESHOLD"])
        try:
            os.remove(HEARTBEAT_CALIBRATION_FILE)
        except FileNotFoundError:
            pass
        except Exception:
            logger.exception("Could not delete %s", HEARTBEAT_CALIBRATION_FILE)
        self._reset_all_heartbeats(reset_beat_counts=True)
        self.calibration_status = {"state": "idle", "note": "reset to defaults"}
        logger.info("Heartbeat calibration reset to defaults")

    @classmethod
    def _as_egg_id(cls, value):
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError("egg ids must be whole numbers, got %r" % (value,))
        if not 0 <= value < cls.NUM_EGGS:
            raise ValueError("egg id %d is out of range (0 to %d)" % (value, cls.NUM_EGGS - 1))
        return value

    def _validate_cal_eggs(self, live_eggs, dead_eggs):
        labelled = live_eggs + dead_eggs
        if not live_eggs or not dead_eggs or len(set(labelled)) != len(labelled):
            return "need at least one live and one dead egg, no overlap"
        for e in labelled:
            if self.heartbeat_sensors[e] is None:
                return "egg %s has no mounted sensor" % e
        return None

    def start_heartbeat_calibration(self, live_eggs, dead_eggs):
        try:
            live = [self._as_egg_id(e) for e in live_eggs]
            dead = [self._as_egg_id(e) for e in dead_eggs]
        except (TypeError, ValueError) as exc:
            return False, str(exc)
        reason = self._validate_cal_eggs(live, dead)
        if reason:
            return False, reason
        with self._cal_start_lock:
            if self.calibration_status.get("state") in ("starting", "settling", "measuring"):
                return False, "calibration already running"
            self.calibration_status = {"state": "starting"}
            threading.Thread(target=self._run_calibration, args=(live, dead),
                             name="hb-calibrate", daemon=True).start()
        return True, None

    def _run_calibration(self, live, dead):
        try:
            self.calibrate_heartbeat(live, dead)
        except Exception:
            logger.exception("Heartbeat calibration crashed")
            self._cal_fail("unexpected error -- see the log")

    # Sets the SNR threshold using eggs known to be live or not. It waits for stable
    # signals, samples each egg's SNR, then picks a value between the two groups.
    # If the groups overlap, the old threshold is kept.
    def calibrate_heartbeat(self, live_eggs, dead_eggs, settle_s=CAL_SETTLE_S,
                            measure_s=CAL_MEASURE_S, settle_max_s=CAL_SETTLE_MAX_S):
        try:
            live_eggs = [self._as_egg_id(e) for e in live_eggs]
            dead_eggs = [self._as_egg_id(e) for e in dead_eggs]
        except (TypeError, ValueError) as exc:
            return self._cal_fail(str(exc))
        labelled = live_eggs + dead_eggs
        reason = self._validate_cal_eggs(live_eggs, dead_eggs)
        if reason:
            return self._cal_fail(reason)

        self._reset_all_heartbeats()
        self.calibration_status = {"state": "settling", "seconds": settle_s}
        logger.info("Calibrating heartbeat: live=%s dead=%s", live_eggs, dead_eggs)
        if self._heartbeat_stop.wait(settle_s):
            return self._cal_fail("stopped")

        need = int(HB_MIN_FILL_S * HB_FS)
        waited = settle_s
        while True:
            pending = [e for e in labelled
                       if len(self._spectral[e].buf) < need or self._spectral[e].analyses == 0]
            if not pending:
                break
            if waited >= settle_max_s:
                return self._cal_fail(
                    "egg %s never got a clean %.0f s signal window in %.0f s -- is it seated on its sensor, "
                    "and has the LED level stopped changing?" % (pending[0], HB_MIN_FILL_S, waited)
                )
            self.calibration_status = {"state": "settling", "seconds": waited, "waiting_for": pending}
            if self._heartbeat_stop.wait(1.0):
                return self._cal_fail("stopped")
            waited += 1.0

        with self._cal_lock:
            self._cal_samples = {e: [] for e in labelled}
            self._cal_polls   = {e: 0 for e in labelled}
            self._cal_present = {e: 0 for e in labelled}
            self._cal_last_analysis = {}
            self._cal_active  = True
        self.calibration_status = {"state": "measuring", "seconds": measure_s}
        self._heartbeat_stop.wait(measure_s)
        with self._cal_lock:
            self._cal_active = False
            samples_by_egg = {e: list(v) for e, v in self._cal_samples.items()}
            polls_by_egg   = dict(self._cal_polls)
            present_by_egg = dict(self._cal_present)

        stats = {}
        for e in labelled:
            polls, present_n, snrs = polls_by_egg[e], present_by_egg[e], samples_by_egg[e]
            if polls == 0 or present_n / polls < CAL_MIN_PRESENT:
                return self._cal_fail(
                    "egg %d wasn't detected as present for %.0f%% of the window -- "
                    "is it seated on its sensor?" % (e, 100 * CAL_MIN_PRESENT)
                )
            if not snrs:
                return self._cal_fail(
                    "egg %d had no finished spectral analysis in the window -- measure_s must be longer than "
                    "HB_ANALYZE_EVERY_S (%.0f s)" % (e, HB_ANALYZE_EVERY_S)
                )
            stats[e] = {"snr_p25": _percentile(snrs, 25), "snr_p95": _percentile(snrs, 95)}

        live_snr = min(stats[e]["snr_p25"] for e in live_eggs)
        dead_snr = max(stats[e]["snr_p95"] for e in dead_eggs)
        result = {"per_egg": stats, "weakest_live_snr": live_snr, "strongest_dead_snr": dead_snr}

        if live_snr < dead_snr * CAL_MIN_SEPARATION:
            self.calibration_status = {
                "state": "failed", "applied": False, **result,
                "reason": "live and dead eggs overlap in spectral SNR -- thresholds left unchanged",
            }
            logger.warning("Heartbeat calibration inconclusive: %s", self.calibration_status)
            return self.calibration_status

        new_snr = max(CAL_MIN_SNR_THRESHOLD, (live_snr * dead_snr) ** 0.5)
        if new_snr >= live_snr:
            self.calibration_status = {
                "state": "failed", "applied": False, **result,
                "reason": "the weakest live egg is not clearly above the noise floor (%.1f) -- "
                          "thresholds left unchanged" % CAL_MIN_SNR_THRESHOLD,
            }
            logger.warning("Heartbeat calibration inconclusive: %s", self.calibration_status)
            return self.calibration_status

        _apply_thresholds(new_snr)
        try:
            tmp = HEARTBEAT_CALIBRATION_FILE + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"HB_SNR_THRESHOLD": new_snr,
                           "live_eggs": live_eggs, "dead_eggs": dead_eggs,
                           "calibrated_at": time.strftime("%Y-%m-%d %H:%M:%S")}, f, indent=2)
            os.replace(tmp, HEARTBEAT_CALIBRATION_FILE)
        except Exception:
            logger.exception("Could not save heartbeat calibration")
        self.calibration_status = {"state": "done", "applied": True,
                                   "HB_SNR_THRESHOLD": new_snr, **result}
        logger.info("Heartbeat calibration applied: HB_SNR_THRESHOLD=%.2f", new_snr)
        return self.calibration_status

    def _cal_fail(self, reason):
        self._cal_active = False
        self.calibration_status = {"state": "failed", "applied": False, "reason": reason}
        logger.warning("Heartbeat calibration failed: %s", reason)
        return self.calibration_status

    def get_heartbeat_bpm(self, egg_id):
        if not (0 <= egg_id < self.NUM_EGGS):
            logger.warning("get_heartbeat_bpm called with invalid egg_id=%s", egg_id)
            return None
        with self._heartbeat_lock:
            return self._heartbeat_state[egg_id]["bpm"]

    def get_heartbeat_status(self, egg_id):
        if not (0 <= egg_id < self.NUM_EGGS):
            logger.warning("get_heartbeat_status called with invalid egg_id=%s", egg_id)
            return None
        with self._heartbeat_lock:
            return dict(self._heartbeat_state[egg_id])

    def get_beat_counts(self):
        with self._heartbeat_lock:
            return list(self._beat_counts)

    def get_and_clear_beat_flags(self):
        with self._heartbeat_lock:
            flags = list(self._beat_flags)
            self._beat_flags = [False] * self.NUM_EGGS
        return flags

    def _measure_water_distance_cm(self):
        GPIO.output(self.TRIG_PIN, GPIO.HIGH)
        time.sleep(self.TRIGGER_PULSE_S)
        GPIO.output(self.TRIG_PIN, GPIO.LOW)

        deadline = time.monotonic() + self.ECHO_TIMEOUT_S
        pulse_start = time.monotonic()
        while GPIO.input(self.ECHO_PIN) == GPIO.LOW:
            pulse_start = time.monotonic()
            if pulse_start > deadline:
                return None

        pulse_end = pulse_start
        while GPIO.input(self.ECHO_PIN) == GPIO.HIGH:
            pulse_end = time.monotonic()
            if pulse_end > deadline:
                return None

        pulse_duration = pulse_end - pulse_start
        return (pulse_duration * self.SPEED_OF_SOUND_CM_S) / 2.0

    def _read_water_distance_cm(self):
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
        pts = sorted(self.WATER_CALIBRATION)
        if distance_cm <= pts[0][0]:
            return pts[0][1]
        if distance_cm >= pts[-1][0]:
            return pts[-1][1]
        for (d0, v0), (d1, v1) in zip(pts, pts[1:]):
            if d0 <= distance_cm <= d1:
                frac = (distance_cm - d0) / (d1 - d0)
                return v0 + frac * (v1 - v0)
        return pts[-1][1]

    WATER_POLL_INTERVAL_S = 10.0
    WATER_MAX_STALE_S     = 90.0

    @contextlib.contextmanager
    def _quiet_onewire(self, timeout=1.5):
        got = self._onewire_lock.acquire(timeout=timeout)
        try:
            yield got
        finally:
            if got:
                self._onewire_lock.release()

    def _ping_water(self):
        with self._dht_lock:
            with self._quiet_onewire():
                with self._water_lock:
                    return self._read_water_distance_cm()

    def _water_loop(self):
        while not self._water_stop.is_set():
            try:
                distance_cm = self._ping_water()
            except Exception:
                logger.exception("Failed to read HC-SR04 water level sensor")
                distance_cm = None
            if distance_cm is not None:
                with self._water_cache_lock:
                    self._last_water_distance = distance_cm
                    self._last_water_ts = time.monotonic()
            self._water_first.set()
            self._water_stop.wait(self.WATER_POLL_INTERVAL_S)

    def _cached_water_distance(self):
        if not self._water_sensor_ready:
            return None
        if self._last_water_ts == float("-inf"):
            self._water_first.wait(timeout=3.0)
        with self._water_cache_lock:
            if (self._last_water_distance is not None
                    and time.monotonic() - self._last_water_ts < self.WATER_MAX_STALE_S):
                return self._last_water_distance
        return None

    def get_water_ml(self):
        distance_cm = self._cached_water_distance()
        if distance_cm is None:
            return None
        if distance_cm < self.WATER_MIN_VALID_CM:
            return self.WATER_TANK_CAPACITY_ML
        return self._water_distance_to_ml(distance_cm)

    def _classify_water(self, distance_cm):
        if distance_cm >= self.WATER_LOW_CM:
            return 0
        if distance_cm < self.WATER_MIN_VALID_CM:
            return 2
        if self._water_distance_to_ml(distance_cm) >= self.WATER_FULL_ML:
            return 2
        return 1

    def get_water(self):
        distance_cm = self._cached_water_distance()
        if distance_cm is None:
            return None
        return self._classify_water(distance_cm)

    def get_water_debug(self):
        if not self._water_sensor_ready:
            return {"ready": False}
        raw = []
        with self._dht_lock:
            with self._quiet_onewire():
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
            level = {0: "LOW", 1: "OK", 2: "FULL"}[self._classify_water(distance)]
        return {
            "ready": True,
            "raw_pings_cm": raw,
            "distance_cm": distance,
            "estimated_ml": None if ml is None else round(ml, 1),
            "level": level,
            "calibration": self.WATER_CALIBRATION,
            "low_cm": self.WATER_LOW_CM,
            "full_ml": self.WATER_FULL_ML,
        }

    def get_ages(self):
        now = time.monotonic()

        def age(ts):
            return None if ts == float("-inf") else round(now - ts, 1)

        with self._temp_cache_lock:
            temp_ts = self._last_temp_ts
        with self._dht_cache_lock:
            humidity_ts = self._last_humidity_ts
        with self._water_cache_lock:
            water_ts = self._last_water_ts
        return {"temp": age(temp_ts), "humidity": age(humidity_ts),
                "co2": age(self._last_co2_ts), "water": age(water_ts)}

    def cleanup(self):
        self._heartbeat_stop.set()
        self._heartbeat_thread.join(timeout=2)

        self._scd40_stop.set()
        self._scd40_thread.join(timeout=2)

        self._water_stop.set()
        if self._water_thread is not None:
            self._water_thread.join(timeout=2)
        self._onewire_stop.set()
        self._onewire_thread.join(timeout=3)

        self._dht_stop.set()
        self._dht_thread.join(timeout=5)
        try:
            if self.dht_sensor is not None:
                self.dht_sensor.exit()
        except Exception:
            logger.exception("Failed to release DHT22")
        try:
            GPIO.output(self.DHT22_POWER_PIN, GPIO.LOW)
            GPIO.cleanup(self.DHT22_POWER_PIN)
        except Exception:
            logger.exception("Failed to release DHT22 power pin")

        if self._water_sensor_ready:
            try:
                GPIO.cleanup([self.TRIG_PIN, self.ECHO_PIN])
            except Exception:
                logger.exception("Failed to release HC-SR04 pins")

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