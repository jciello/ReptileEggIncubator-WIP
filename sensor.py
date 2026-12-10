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

# Effective FIFO rate (ADC 100/s averaged by SAMPLE_AVERAGE), taken from the driver so it cannot go stale. This used to be
# a hard coded 50. PulseDetector (the DC_ALPHA / LP*_ALPHA filters below) is only used for target presence and the LED
# AGC; its beat output is not used. Heartbeats and BPM come from SpectralHeartbeatDetector, whose HB_SNR_THRESHOLD is the
# value calibrate_heartbeat() learns and saves to heartbeat_calibration.json.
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
# reflected IR is roughly proportional to LED amplitude, so compare IR counts PER LED STEP. 
PRESENT_COUNTS_PER_LED_STEP = 700
MIN_PERFUSION_INDEX = 0.05

# After a target has been gone this long, restore the LEDs to their amplitude at power on to avoid wasting power on a dead sensor.
LED_RESET_AFTER_ABSENT_S = 1.0

RED_LED_AMPLITUDE_DEFAULT = 0x1F
IR_LED_AMPLITUDE_DEFAULT  = 0x1F
LED_AMPLITUDE_MIN         = 0x04
LED_AMPLITUDE_MAX         = 0xFF
# A reflected egg pulse is tiny (<~5 counts at 86k vs ~52 counts of noise), so the LEDs run bright.
# The 18 bit full scale is 262143, so 170k plus or minus 20k leaves headroom. Revert to 100000/15000 if IR pins at 262143.
AGC_TARGET_DC    = 170000
AGC_DC_DEADBAND  = 20000
AGC_STEP         = 4      # smallest LED change per pass (used near the target)
# Far from the target the step is proportional: AGC_GAIN of the way to the amplitude that would hit AGC_TARGET_DC (IR is
# roughly proportional to LED amplitude), at most AGC_MAX_STEP. The DC estimate lags an LED change by about 2 s, so a
# gain of 1 would overshoot. Going from the default 0x1F to ~170 takes ~7 passes this way instead of ~35 fixed steps,
# and every pass clears the spectral window, so a shorter ramp means BPM appears sooner after an egg is placed.
AGC_MAX_STEP     = 24
AGC_GAIN         = 0.5
AGC_INTERVAL_SEC = 1.0

# Heartbeat calibration. In a 1 h log with 8 channels, empty sensor IR at the default LED current sat
# between ~1.7k and ~11.3k counts (14.4k when disturbed), so TARGET_DC_THRESHOLD = 20000 clears it.
# Once something was placed on a sensor the AGC drove IR to about 100k to 113k for every object, live egg or
# not, so DC level can't tell a heartbeat from a dead object.
HEARTBEAT_CALIBRATION_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "heartbeat_calibration.json"
)
CAL_SETTLE_S     = 60.0   # minimum wait before measuring; it then also waits until every labelled egg has a clean spectral window
CAL_SETTLE_MAX_S = 300.0  # give up waiting for the AGC to settle after this long
CAL_MEASURE_S    = 30.0   # window over which pulse statistics are collected
CAL_MIN_PRESENT  = 0.80   # each labelled egg must be 'present' this fraction of the window
CAL_MIN_SEPARATION = 1.25  # weakest live egg's spectral SNR must beat the strongest dead one's by this factor
CAL_MAX_SAMPLES  = 20000
CAL_MIN_SNR_THRESHOLD = 3.5  # never calibrate below this: peaks from noise alone reach about 2.4 to 3x the median

def _percentile(values, pct):
    v = sorted(values)
    return v[min(len(v) - 1, int(len(v) * pct / 100.0))]


def _agc_delta(amp, dc):
    """Signed LED amplitude change for one AGC pass (0 = inside the deadband or already at a limit)."""
    if dc > AGC_TARGET_DC + AGC_DC_DEADBAND and amp > LED_AMPLITUDE_MIN:
        direction = -1
    elif dc < AGC_TARGET_DC - AGC_DC_DEADBAND and amp < LED_AMPLITUDE_MAX:
        direction = 1
    else:
        return 0
    ideal = amp * AGC_TARGET_DC / max(dc, 1.0)
    size = AGC_GAIN * abs(ideal - amp)
    return direction * int(round(min(max(size, AGC_STEP), AGC_MAX_STEP)))


# Seconds between sweeps over the 8 sensors. This must stay well under the FIFO's depth of 32 samples divided by HB_FS
# (32 / 25 = 1.28 s). Polling too slowly overflows the FIFO and the spectral detector sees its own
# polling as a ~60 BPM "heartbeat".
HEARTBEAT_POLL_INTERVAL = 0.5
# The loop is scheduled on a fixed deadline (start of sweep to start of sweep), so the period really is
# HEARTBEAT_POLL_INTERVAL and does not drift by the sweep time. If a sweep alone takes longer than this, the FIFO
# (1.28 s deep) is at risk, so it is logged (at most once a minute).
HEARTBEAT_SWEEP_WARN_S = 1.0

# Heartbeat sensors can be plugged in at any time, and the poll loop mounts unmounted ones as soon as they answer.
HEARTBEAT_RESCAN_INTERVAL_S = 50.0
# A rescan mounts one sensor, then looks again after this long, so a sweep of the already mounted sensors runs between
# mounts (each mount takes ~0.3 s during which their FIFOs are not drained).
HEARTBEAT_REMOUNT_GAP_S     = 1.0
# A mounted sensor with no successful read for this long is unmounted (dropped from the dashboard
# and egg count) until the rescan finds it again.
HEARTBEAT_DROP_AFTER_S      = 5.0
# A failing sensor can hold the shared I2C bus for the length of each timeout, which starves the CO2 sensor, so it is also
# unmounted after this many failed reads in a row instead of waiting out the full time above.
HEARTBEAT_DROP_AFTER_FAILS  = 3
# A sensor that keeps dropping out is retried less and less often (doubling each time) up to this limit, so a broken one
# does not keep tying up the bus. A sensor that stays healthy for HEARTBEAT_HEALTHY_AFTER_S starts over at the normal rate.
HEARTBEAT_MAX_RETRY_S       = 300.0
HEARTBEAT_HEALTHY_AFTER_S   = 120.0

# The SCD40 may not be ready as soon as the I2C bus comes up, so a few spaced out attempts at startup
# ride out a boot hiccup.
SCD40_INIT_MAX_ATTEMPTS  = 3
SCD40_INIT_RETRY_DELAY_S = 1.0

# If startup still fails, the SCD40 reader thread retries every this many seconds (see _maybe_reinit_scd40()),
# so CO2 can recover without restarting the app.
SCD40_REINIT_INTERVAL_S = 60.0
SCD40_FAILS_BEFORE_RESET = 3
# One CRC or I/O error on a noisy bus is normal and the next try usually works, so a read gets this many tries
# (SCD40_RETRY_GAP_S apart) before it counts as one failure toward SCD40_FAILS_BEFORE_RESET.
SCD40_READ_ATTEMPTS = 3
SCD40_RETRY_GAP_S   = 0.3

# Automatic self-calibration (ASC). The SCD40 ships with it ON: it assumes the lowest CO2 it sees over about a week is outdoor
# air (~400 ppm) and shifts its reading to match. Inside a closed incubator CO2 may never drop that low, so ASC would slowly
# drag the readings below the truth. False = off (with it off, the sensor drifts a little over years; see forced recalibration
# in fresh air if you ever need it). The setting lives in volatile memory, so it is re-applied on every (re)initialisation.
SCD40_AUTO_CALIBRATION = False

# Forced recalibration against a reference meter while the app keeps running (Sensor.calibrate_co2, POST /api/co2/calibrate).
# Sensirion requires the sensor to have been measuring for at least 3 minutes in the reference air; the other limits refuse a
# calibration against air that is not steady, or against a target that is clearly not what the sensor is looking at.
SCD40_CAL_MIN_RUN_S      = 180.0
SCD40_CAL_MIN_SAMPLES    = 4        # fresh readings (one per SCD40_POLL_INTERVAL_S) that must fall inside the window below
SCD40_CAL_WINDOW_S       = 330.0
SCD40_CAL_MAX_SPREAD_PPM = 30       # max minus min of those readings
SCD40_CAL_MAX_GAP_PPM    = 500      # refuse a target further than this from what the sensor reads (typo or wrong air)
SCD40_CAL_TARGET_RANGE   = (400, 2000)

# The SCD40 makes a new CO2 sample about every 5 s but is only read every SCD40_POLL_INTERVAL_S, so the CO2 value on the
# dashboard (and the vent's view of it) updates at that slower rate.
# A 10 s interval was tried and the sensor kept being restarted by the no-sample watchdog, so this is back to the original 60 s.
SCD40_POLL_INTERVAL_S = 60.0
SCD40_NO_SAMPLE_RESET_S = 30.0  # no NEW sample for this long (AND SCD40_EMPTY_READS_BEFORE_RESET empty reads in a row) = restart it
SCD40_EMPTY_READS_BEFORE_RESET = 3
SCD40_LOCK_TIMEOUT_S  = 5.0     # longest the reader waits for the shared I2C bus before skipping that read
SCD40_STUCK_BUS_S     = 20.0    # an I2C transaction never takes this long: the bus lock must have leaked, so it is forced free
SCD40_BUSY_RETRY_S    = 3.0     # if the bus was busy, try again after this instead of waiting a whole poll interval
# If a read fails, keep serving the last good value this long before reporting None. It must exceed
# SCD40_POLL_INTERVAL_S by enough to ride out a few missed reads.
SCD40_MAX_STALE_S = 150.0   # must exceed SCD40_POLL_INTERVAL_S by enough to ride out one missed read

# When True, prints a diagnostic line for each egg (raw IR, DC baseline, amplitude, flags, LED power)
# and a line on every confirmed beat.
DEBUG_HEARTBEAT        = False
DEBUG_LOG_INTERVAL_SEC = 1.0


# Spectral egg heartbeat detector. The egg signal is far below the noise of about 52 counts, so peak detection
# can't work. Instead the last HB_WINDOW_S of samples is analysed with a Fourier transform for ONE narrow peak in the
# band from 60 to 330 BPM that beats the noise floor by HB_SNR_THRESHOLD (peaks from noise alone reached about 2.4 to 3x the
# median). Watch "snr" on /api/pulse to tune it.
HB_FS             = float(package_max30105.SAMPLE_RATE_HZ)   # effective FIFO rate (ADC 100/s averaged by SAMPLE_AVERAGE)
HB_WINDOW_S       = 60.0    # analysis window (longer = can find weaker pulses, reacts slower)
HB_MIN_FILL_S     = 30.0    # first analysis once this much data is buffered
HB_ANALYZE_EVERY_S = 3.0
# BPM accuracy correction. The MAX30105 sample clock is only accurate to a few percent, so every BPM
# is off by the same factor. finger_calibration.py prints the value to put here (1.000 = no correction).
HB_BPM_SCALE      = 1.000
HB_MIN_BPM        = 60.0
HB_MAX_BPM        = 330.0
HB_SNR_THRESHOLD  = 4.5     # peak amplitude / median band amplitude
HB_LOCK_TOLERANCE = 0.06
HB_CONFIRM_HITS   = 3       # consecutive agreeing windows to report a BPM
HB_LOSE_AFTER     = 3       # consecutive failed windows before dropping it
HB_MAX_GAP_SAMPLES = int(5 * HB_FS)   # FIFO overflow gaps up to 5 s are bridged by interpolation

# Factory value, kept so reset_heartbeat_calibration() can restore it.
_DEFAULT_THRESHOLDS = {"HB_SNR_THRESHOLD": HB_SNR_THRESHOLD}


def _apply_thresholds(hb_snr_threshold):
    """Updates the module-level gate SpectralHeartbeatDetector.analyze() reads on every analysis."""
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
        self.snr = 0.0
        self.peak_bpm = None
        self.phase = 0.0
        self.last_t = None
        self.last_read = None
        self.poll_dt = None      # smoothed seconds between reads of this sensor
        self.overflows = 0
        self.analyses = 0        # finished analyze() calls since the last reset
        self.filled = 0          # samples synthesised to bridge overflow gaps
        self.received = 0

    def clear_buffer(self):
        """Sample stream had a gap or a step (LED current change) -- the old window is no longer usable."""
        self.buf.clear()
        self.since = 0

    def add(self, samples):
        self.buf.extend(samples)
        self.since += len(samples)

    def feed(self, samples, t_read, overflowed):
        """
        Add freshly drained samples. If the 32-deep FIFO wrapped (polled slower than its 1.28 s depth), estimate how
        many samples were lost and bridge the gap by linear interpolation instead of discarding the window.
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
            elif self.buf and lost > HB_MAX_GAP_SAMPLES:
                # Only a genuinely large loss breaks the window. lost <= 0 means nothing went missing (e.g. a
                # stale overflow flag), and used to wipe the buffer on every poll so the 30 s fill never finished.
                self.clear_buffer()
        self.last_read = t_read
        self.received += len(samples)
        self.add(samples)

    def due(self):
        return (len(self.buf) >= HB_MIN_FILL_S * HB_FS
                and self.since >= HB_ANALYZE_EVERY_S * HB_FS)

    def analyze(self):
        self.since = 0
        self.analyses += 1
        x = np.asarray(self.buf, dtype=float)
        k = int(HB_FS)                                # 1 s moving average high pass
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
    AC-coupled peak detector with an adaptive envelope and an outlier-rejecting inter-beat-interval
    history. Feed it raw IR samples + timestamps; it reports beats and a smoothed BPM.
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


class _FairLock:
    """
    First come, first served lock for the shared I2C bus.

    A plain threading.Lock lets the fast heartbeat loop (which grabs the bus about 16 times every half second) keep
    winning the race against the slower SCD40 reader, so the SCD40 could wait seconds for a turn. Here threads are
    served in the order they asked, so nobody waits longer than the transactions queued ahead of them. It also
    remembers who holds the bus and since when, which makes a "bus busy" warning say what the culprit was.
    """

    def __init__(self, on_release=None):
        self._on_release = on_release   # runs just before the lock is handed on, still exclusively ours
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
        """Seconds the current holder has had the lock (0 if free)."""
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
    """
    Wraps all incubator sensors: DHT22 humidity, DS18B20 temperature (1-Wire), SCD40 CO2 (I2C),
    8x MAX30105 heartbeat sensors behind one PCA9548A/TCA9548A mux (each with a PulseDetector),
    and an HC-SR04 water-level sensor.
    """

    NUM_EGGS = 8
    ONE_WIRE_BASE_DIR = "/sys/bus/w1/devices/"

    # HC SR04 on an upside down 900 ml bottle. The sensor sits on the bottle's base facing down at the water,
    # so a SHORT distance = FULL and a LONG one = EMPTY. ECHO outputs 5V and MUST be stepped down (e.g. a
    # 1k/2k divider) before the Pi, since its GPIOs aren't 5V tolerant.
    TRIG_PIN = 23
    ECHO_PIN = 24

    SPEED_OF_SOUND_CM_S = 34300.0   # ~343 m/s at room temperature
    ECHO_TIMEOUT_S       = 0.03     # ~4m round trip is the HC SR04 rated max range
    TRIGGER_PULSE_S      = 0.00001  # 10us trigger pulse per datasheet

    WATER_TANK_CAPACITY_ML = 900.0

    # Calibration data as (distance_cm from sensor to water surface, volume_ml) pairs in any order. The bottle is not
    # a straight tube, so a table beats one line. Measure by pouring known amounts (0, 100, 300, ... 900 ml)
    # and noting the distance from /api/water/debug. With only the two end points below the bottle is treated as a
    # straight tube, so add intermediate points once measured. Keep the full end >= ~2.5 cm from the sensor (it
    # can't measure closer than ~2 cm). Measured empty is 10.05 cm and the full end is still an estimate.
    WATER_CALIBRATION = [
        (3.6,  900.0),
        (10.0,   0.0),
    ]

    # get_water() levels (0 = LOW, 1 = OK, 2 = FULL). There is no hysteresis here, since control.py's
    # throttling handles repeat triggers.
    # LOW is decided by DISTANCE: the sensor faces down at the water, so the surface getting farther away means
    # less water. At or beyond WATER_LOW_CM the level reads LOW (warning), and it keeps reading LOW for every
    # farther distance. Set it to the distance you calibrated as "low", e.g. 20.0.
    WATER_LOW_CM  = 10.0
    # FULL is still decided by volume.
    WATER_FULL_ML = 850.0

    # Each reading takes the MEDIAN of this many pings (the narrow bottle gives stray echoes) and
    # the HC SR04 needs ~60 ms between pings.
    WATER_SAMPLES    = 5
    WATER_PING_GAP_S = 0.07

    # Echoes closer than this are in the HC SR04's blind zone and are treated as FULL.
    WATER_MIN_VALID_CM = 2.0

    def __init__(self):
        _load_saved_calibration()
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        # One lock per physical sensor, because the DHT22 and HC SR04 are bit banged GPIO timing loops that corrupt
        # each other if two threads hit them at once. The water thread also takes _dht_lock (always _dht_lock first, then
        # _water_lock) so its busy-wait never overlaps a DHT22 read.
        self._dht_lock      = threading.Lock()
        self._onewire_lock  = threading.Lock()
        self._onewire_fail_since = None
        self._last_onewire_reset = float("-inf")
        self._water_lock    = threading.Lock()
        # HC-SR04 readings come from a background thread (see _water_loop) and are served from this cache, so neither
        # app.py nor control.py ever blocks on the ~0.4 s busy-wait of 5 pings.
        self._water_cache_lock    = threading.Lock()
        self._last_water_distance = None
        self._last_water_ts       = float("-inf")
        self._water_first         = threading.Event()
        self._water_stop          = threading.Event()
        self._water_thread        = None
        # Same for the DS18B20: a sysfs read blocks ~0.75 s while the sensor converts, which used to stretch control.py's
        # 1 s loop to ~1.75 s and queue app.py's reads behind it.
        self._temp_cache_lock = threading.Lock()
        self._last_temp       = None
        self._last_temp_ts    = float("-inf")
        self._onewire_first   = threading.Event()
        self._onewire_stop    = threading.Event()

        # The DHT22 is powered through an IRLZ44N so it can be rebooted by cutting power (see
        # _power_cycle_dht()). Power it up and let it boot before creating the driver.
        GPIO.setup(self.DHT22_POWER_PIN, GPIO.OUT, initial=GPIO.HIGH)
        time.sleep(self.DHT_POWER_ON_SETTLE_S)
        try:
            self.dht_sensor = adafruit_dht.DHT22(self.DHT22_PIN, use_pulseio=False)
        except Exception:
            # Don't let a DHT22 driver/GPIO problem stop the whole app: _dht_loop counts the failed reads and
            # _power_cycle_dht() re-creates the driver.
            logger.exception("DHT22 initialization failed -- humidity unavailable until it recovers")
            self.dht_sensor = None
        # Last good DHT22 reading, which _dht_loop updates and get_humidity() serves.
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

        # One lock for every transaction on the shared I2C bus (the SCD40 and the muxed MAX30105s), which
        # the heartbeat thread, app.py's poll and control.py's loop all touch.
        self._i2c_lock = _FairLock(on_release=self._heal_bus_lock)
        self._last_bus_heal_log = float("-inf")

        self.i2c = None
        self.scd40 = None
        # Last good SCD40 reading, served between the sensor's ~5 s samples
        # and through brief read hiccups (see get_co2()).
        self._last_co2    = None
        self._last_co2_ts = float("-inf")
        self._co2_history = collections.deque(maxlen=16)   # (monotonic time, ppm) of recent fresh samples, for the calibration steadiness check
        self._co2_cal_guard   = threading.Lock()           # one calibration request at a time
        self._co2_cal_request = None                       # (target ppm, mean before) waiting for the SCD40 thread to apply it
        self._co2_cal_done    = threading.Event()
        self._co2_cal_result  = None                       # dict describing the last attempt
        self._scd40_read_fails = 0
        self._last_scd40_lock_warn = float("-inf")
        self._last_scd40_hang_warn = float("-inf")
        self._scd40_last_cycle = time.monotonic()
        self._scd40_init_ts = time.monotonic()   # when the SCD40 was last (re)started
        self._scd40_not_ready_since = None  # first of a run of reads where it answered but had no sample
        self._scd40_empty_reads = 0         # length of that run
        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
        except Exception:
            logger.exception("Failed to initialize I2C bus")
            self.i2c = None

        if self.i2c is not None:
            self._init_scd40(attempts=SCD40_INIT_MAX_ATTEMPTS, delay_s=SCD40_INIT_RETRY_DELAY_S)
        self._last_scd40_reinit_attempt = time.monotonic()

        self.heartbeat_sensors = [None] * self.NUM_EGGS
        self._mux = None  # created lazily by _get_mux() and kept so rescans reuse it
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
        # One shot "beat since last read" flag for each egg, consumed by get_and_clear_beat_flags().
        self._beat_flags = [False] * self.NUM_EGGS
        # Running beat count for each egg. Reading it consumes nothing, so any number of dashboards can poll it.
        self._beat_counts = [0] * self.NUM_EGGS

        self._ir_amps  = [IR_LED_AMPLITUDE_DEFAULT  for _ in range(self.NUM_EGGS)]
        self._red_amps = [RED_LED_AMPLITUDE_DEFAULT for _ in range(self.NUM_EGGS)]
        self._last_agc = [float("-inf") for _ in range(self.NUM_EGGS)]
        self._hb_absent_since = [None for _ in range(self.NUM_EGGS)]
        self._last_debug_log = [float("-inf") for _ in range(self.NUM_EGGS)]

        self._hb_last_ok     = [time.monotonic() for _ in range(self.NUM_EGGS)]
        self._hb_fail_logged = [False for _ in range(self.NUM_EGGS)]
        self._hb_fail_streak = [0 for _ in range(self.NUM_EGGS)]      # consecutive failed reads
        self._hb_drop_count  = [0 for _ in range(self.NUM_EGGS)]      # drops since it last stayed healthy
        self._hb_retry_after = [0.0 for _ in range(self.NUM_EGGS)]    # no remount attempts before this time
        self._hb_mounted_at  = [time.monotonic() for _ in range(self.NUM_EGGS)]
        self._last_hb_rescan = time.monotonic()
        self._last_sweep_warn = float("-inf")

        self._cal_active  = False
        self._cal_samples = {}   # egg_id maps to [spectral SNR, ...] recorded while present
        self._cal_polls   = {}   # egg_id maps to total polls seen in the window
        self._cal_present = {}   # egg_id maps to samples where the egg was present
        self._cal_last_analysis = {}   # egg_id maps to the spec.analyses count already recorded
        self._cal_lock    = threading.Lock()
        self._cal_start_lock = threading.Lock()   # makes "is one already running?" + "start one" atomic
        self.calibration_status = {"state": "idle"}

        self._heartbeat_stop = threading.Event()
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True
        )
        self._heartbeat_thread.start()

        # The SCD40 is read on its own thread and get_co2() only serves the cache (like the DHT22), so a slow or hung
        # I2C call can never block app.py's poll or control.py's loop.
        self._scd40_stop = threading.Event()
        self._scd40_thread = threading.Thread(target=self._scd40_loop, name="scd40-loop", daemon=True)
        self._scd40_thread.start()

        self._water_sensor_ready = False
        try:
            GPIO.setup(self.TRIG_PIN, GPIO.OUT)
            GPIO.setup(self.ECHO_PIN, GPIO.IN)
            GPIO.output(self.TRIG_PIN, GPIO.LOW)
            time.sleep(0.05)  # let the sensor settle before first ping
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
                )   # -n: fail at once instead of waiting for a password
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError):
                logger.exception("Failed to load kernel module: %s", module)

    def _check_onewire_devices(self):
        """
        One-time startup check so a missing DS18B20 gives a clear log message. 1-Wire must also be enabled
        at the OS level (dtoverlay=w1-gpio in /boot/config.txt, then reboot).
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

    def _heal_bus_lock(self):
        """
        Free the Blinka bus lock if a failed transaction left it set. TCA9548A_Channel.unlock() first writes the
        "all channels off" byte to the multiplexer and only then releases the bus lock, and try_lock() writes the
        channel select after taking it. If either write fails (a sick sensor, a noisy bus) the lock is never released,
        and the next try_lock() spins forever while holding our lock, which freezes every other I2C user.
        Everything that touches the bus goes through self._i2c_lock, so whenever this runs nobody legitimately owns the
        bus lock and finding it set means it leaked. Returns True if it had leaked. Never raises, never does I2C.
        """
        i2c = getattr(self, "i2c", None)
        if i2c is None:
            return False
        try:
            if i2c.try_lock():      # it was free: put it back
                i2c.unlock()
                return False
            i2c.unlock()            # set although nobody should own it: it leaked
        except Exception:
            return False
        now = time.monotonic()
        if now - self._last_bus_heal_log >= 30:
            self._last_bus_heal_log = now
            logger.warning("A failed I2C transaction left the bus lock set -- released it")
        return True

    def _mux_deselect_all(self):
        """
        Switch every multiplexer channel off, so nothing behind it (a failing sensor can hold its channel's lines low)
        can disturb devices on the main bus such as the SCD40. A transaction that failed half way may have skipped the
        normal deselect. Caller must hold self._i2c_lock. Never raises.
        """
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
        """
        Return the shared mux, creating it on first use; None if it is not answering.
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

    def _sleep_off_bus(self, seconds):
        """
        sleep() for MAX30105.setup() that gives the I2C bus back while waiting. Caller holds self._i2c_lock; the lock is
        re-taken before returning, so the caller's `with` block still ends normally. Without this a mount kept the SCD40
        and every other sensor off the bus for ~0.3 s (about 2.4 s for all 8 at startup).
        """
        self._i2c_lock.release()
        try:
            time.sleep(seconds)
        finally:
            self._i2c_lock.acquire()

    def _try_mount_heartbeat(self, egg_id, quiet=False):
        """
        Bring up the MAX30105 on this egg's mux channel; returns the driver or None. quiet=True suppresses
        logging for periodic rescans. Caller must hold self._i2c_lock.
        """
        mux = self._get_mux(quiet=quiet)
        if mux is None:
            return None
        try:
            sensor_instance = package_max30105.MAX30105(mux[egg_id])
            sensor_instance.setup(sleep=self._sleep_off_bus)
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
        Startup pass: set up the I2C mux and mount a MAX30105 on each channel. Sensors not found here are
        picked up later by _rescan_heartbeat_sensors().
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
        Mount the first unmounted channel that now answers (missing at startup, unplugged or dropped), running setup()
        from scratch. Returns True if one was mounted. It stops after one so the heartbeat loop can run a sweep before
        the next mount (see HEARTBEAT_REMOUNT_GAP_S); channels that don't answer are skipped quickly.
        """
        if self.i2c is None:
            return False
        for egg_id in range(self.NUM_EGGS):
            if self._heartbeat_stop.is_set():
                return False
            if self.heartbeat_sensors[egg_id] is not None:
                continue
            if time.monotonic() < self._hb_retry_after[egg_id]:
                continue   # recently dropped for errors: give the bus a rest before trying again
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

    def _heartbeat_loop(self):
        """
        Background poll loop: read each mounted MAX30105, feed its PulseDetector, update live state and beat
        flags, and run an AGC pass that nudges LED current toward a target DC level so shell thickness or
        distance does not clip or starve the signal.
        """
        next_poll = time.monotonic()
        while not self._heartbeat_stop.is_set():
            now = time.monotonic()
            sweep_start = now

            if now - self._last_hb_rescan >= HEARTBEAT_RESCAN_INTERVAL_S:
                self._last_hb_rescan = now
                try:
                    if self._rescan_heartbeat_sensors():
                        # Mounted one: check the remaining channels again soon, after a sweep has run.
                        self._last_hb_rescan = time.monotonic() - HEARTBEAT_RESCAN_INTERVAL_S + HEARTBEAT_REMOUNT_GAP_S
                except Exception:
                    logger.exception("Heartbeat rescan failed -- will retry")

            for egg_id, sensor_instance in enumerate(self.heartbeat_sensors):
                if sensor_instance is None:
                    continue

                # Fresh clock for every egg: `now` taken at the start of the sweep would be stale by the time the later
                # eggs are reached (and much more so if an earlier sensor was slow).
                now = time.monotonic()
                try:
                    with self._i2c_lock:
                        samples, overflowed = sensor_instance.read_fifo()
                    t_read = time.monotonic()
                except Exception as exc:
                    self._hb_fail_streak[egg_id] += 1
                    # One short line per failure streak, not a traceback per poll.
                    if not self._hb_fail_logged[egg_id]:
                        self._hb_fail_logged[egg_id] = True
                        logger.warning(
                            "Heartbeat sensor read failed for egg #%d: %s", egg_id, exc
                        )
                    # Make sure the failed transaction did not leave this egg's mux channel switched on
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
                now = t_read   # every timestamp below belongs to the moment this egg's FIFO was drained
                self._hb_last_ok[egg_id] = now
                self._hb_fail_streak[egg_id] = 0
                if now - self._hb_mounted_at[egg_id] >= HEARTBEAT_HEALTHY_AFTER_S:
                    self._hb_drop_count[egg_id] = 0   # it has been fine for a while: back to the normal retry rate
                if self._hb_fail_logged[egg_id]:
                    self._hb_fail_logged[egg_id] = False
                    logger.info("Heartbeat sensor for egg #%d is responding again", egg_id)

                # Guard the whole body for each egg, because an uncaught exception here would silently kill the daemon thread
                # and stop polling for every egg.
                try:
                    if not samples:
                        continue
                    ir_raw = samples[-1]
                    if ir_raw == 0:
                        # 0 means "no new FIFO sample" and is not an IR reading. Feeding it to the detector reset it every cycle
                        # and stopped the AGC ramp. Skip this egg until the next poll.
                        continue

                    detector = self._pulse_detectors[egg_id]
                    # The peak detector still tracks DC level for presence and the AGC, but its beat/BPM output is unused.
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
                        # A dip shorter than LED_RESET_AFTER_ABSENT_S (1 s: the egg bumped, a reading flickered) keeps the
                        # 60 s window and the locked BPM; a longer one resets them below, because the LEDs are reset
                        # then and the AGC ramp invalidates the window anyway. The drained samples are not fed in, and
                        # last_t is cleared so no phantom beats are counted for the gap.
                        spec.last_t = None
                        gone_since = self._hb_absent_since[egg_id]
                        if gone_since is not None and now - gone_since >= LED_RESET_AFTER_ABSENT_S:
                            spec.reset()

                    if self._cal_active:
                        self._record_calibration_sample(egg_id, present, spec)

                    # When the target is gone, after a short debounce restore default LED power so an empty sensor doesn't read as present.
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
                        # Fires once per confirmed heartbeat (~2.5 lines/s per egg), so DEBUG and not INFO.
                        # At INFO it was >1M lines/day of small writes to the SD card.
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
                            # An LED current step is a jump in the IR level. While the AGC ramps they come once per
                            # AGC_INTERVAL_SEC, and left in the window they form a 1 Hz comb (lines at 60, 120, 180 BPM)
                            # that looks like a heartbeat. Drop the window: it refills in HB_MIN_FILL_S. A BPM that was
                            # already locked is kept meanwhile.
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
                                # Some max30105 driver versions don't expose
                                # these setters, so AGC just becomes a no op.
                                pass
                            except Exception:
                                # An uncaught I2C error here once killed the whole heartbeat thread, so log it and retry next AGC_INTERVAL_SEC.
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
                next_poll = time.monotonic()   # fell behind: do not burst to catch up
                delay = 0.0
            self._heartbeat_stop.wait(delay)

    # DHT22 data pin is GPIO27 (header pin 13), board.D27.
    DHT22_PIN = board.D27

    # DHT22 power switch. GPIO6 (pin 31) goes through a 220 ohm resistor to the IRLZ44N gate, with a 10k pull down so the sensor
    # stays off during boot/shutdown. It is a low side switch with 3.3V going to DHT22 VCC, DHT22 GND going to the IRLZ44N drain,
    # and the source going to Pi GND (data pin and its pull up of 4.7k to 10k unchanged). GPIO HIGH = powered.
    DHT22_POWER_PIN = 6

    DHT_POLL_INTERVAL_S = 30
    # Keep serving the last good humidity this long so a few bad reads or a power cycle don't drop it to None.
    # Must outlast a full failure -> power cycle -> first good read: 3 failed polls (~40 s each: ~10 s of retries + the 30 s
    # wait), the 4 s power cycle and one more 30 s wait add up to ~155 s, so 150 dropped humidity to None right before
    # the sensor recovered.
    DHT_MAX_STALE_S = 200
    # This many failed polls in a row (3 x 30 s) means the sensor is wedged, so reboot it through the MOSFET.
    # A single checksum error is normal and does not count.
    DHT_FAILS_BEFORE_POWER_CYCLE = 3
    # DHT22 reads often fail on timing alone, so each poll tries DHT_READ_ATTEMPTS times, DHT_RETRY_GAP_S
    # apart (it needs at least 2 s between reads). Only a failure of all attempts counts toward the power cycle logic.
    DHT_READ_ATTEMPTS = 5
    DHT_RETRY_GAP_S   = 2.5
    DHT_POWER_OFF_S = 2.0              # how long power is cut (lets VCC fully collapse)
    DHT_POWER_ON_SETTLE_S = 2.0
    DHT_POWER_CYCLE_MIN_INTERVAL_S = 60

    def _power_cycle_dht(self):
        """
        Reboot the DHT22 by cutting its power through the IRLZ44N and re-creating the driver.
        Rate-limited by DHT_POWER_CYCLE_MIN_INTERVAL_S.
        """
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
                    with self._quiet_onewire():
                        humidity = self.dht_sensor.humidity
                if humidity is not None:
                    return humidity
            except RuntimeError as exc:
                # Normal now and then, so logged at most every 30 s.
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
        """Background thread: reads the DHT22 every DHT_POLL_INTERVAL_S."""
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
        """
        Latest DHT22 humidity from the background thread's cache, or None if there has been no good
        reading for DHT_MAX_STALE_S. Never touches the sensor, so it's cheap to call from any thread.
        """
        with self._dht_cache_lock:
            if (self._last_humidity is not None
                    and time.monotonic() - self._last_humidity_ts < self.DHT_MAX_STALE_S):
                return self._last_humidity
        return None

    # A DS18B20 read can fail its CRC or return 85.0 (the power on reset value) after a power dip or noise,
    # so retry and reject impossible values.
    ONEWIRE_READ_ATTEMPTS = 3
    ONEWIRE_RETRY_GAP_S = 0.2
    ONEWIRE_POWER_ON_RESET_C = 85.0
    ONEWIRE_VALID_MIN_C = -40.0
    ONEWIRE_VALID_MAX_C = 80.0
        # No valid DS18B20 reading for this long means the bus is wedged, so reload the 1 Wire kernel modules.
    ONEWIRE_FAIL_S_BEFORE_RESET = 30.0
    ONEWIRE_RESET_INTERVAL_S    = 120.0

    # A read itself takes ~0.75 s (the sensor converts during the sysfs read). With a 1 s pause the cycle was ~1.75 s, so the
    # 1 s control loop saw every reading twice; a short pause makes it ~0.85 s, so each control cycle gets a fresh value.
    # After a failed read (e.g. no sensor at all) it waits the longer interval instead of spinning.
    ONEWIRE_POLL_INTERVAL_S      = 0.1
    ONEWIRE_FAIL_POLL_INTERVAL_S = 1.0
    # Serve the cache for at most this long. Short, because control.py holds its own last good value for 10 s after this.
    ONEWIRE_MAX_STALE_S = 5.0

    def get_temperature(self):
        """
        Latest DS18B20 temperature in C from the reader thread's cache, or None if there has been no valid reading
        for ONEWIRE_MAX_STALE_S. Never touches the 1-Wire bus, so it is cheap to call from any thread.
        """
        if self._last_temp_ts == float("-inf"):
            self._onewire_first.wait(timeout=4.0)   # startup: let the first read finish
        with self._temp_cache_lock:
            if (self._last_temp is not None
                    and time.monotonic() - self._last_temp_ts < self.ONEWIRE_MAX_STALE_S):
                return self._last_temp
        return None

    def _onewire_loop(self):
        """
        Background thread: reads the DS18B20 every ONEWIRE_POLL_INTERVAL_S. If there has been no valid reading for
        ONEWIRE_FAIL_S_BEFORE_RESET, reloads the 1-Wire kernel modules (rate-limited).
        """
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
        """Reads the DS18B20 1-Wire temperature sensor. Retries on a bad
        checksum and rejects the 85.0 reset value / out-of-range readings.
        Returns None if no valid reading could be obtained."""
        for attempt in range(self.ONEWIRE_READ_ATTEMPTS):
            try:
                with self._onewire_lock:
                    device_folders = glob.glob(self.ONE_WIRE_BASE_DIR + "28*")
                    if not device_folders:
                        return None   # not detected at all so retrying won't help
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
        (Re)initialize the SCD40, trying up to `attempts` times, `delay_s` apart. Sets self.scd40 on
        success (None on failure) and returns True/False.
        """
        for attempt in range(1, attempts + 1):
            try:
                with self._i2c_lock:
                    self.scd40 = adafruit_scd4x.SCD4X(self.i2c)   # the constructor leaves the sensor idle
                    # Must be set while idle, i.e. before start_periodic_measurement().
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
        """
        Called from the SCD40 reader thread when self.scd40 is None; retries at most once every SCD40_REINIT_INTERVAL_S
        (each attempt can block on an unresponsive sensor) so a failure can self-heal.
        """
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
        """
        One SCD40 read over I2C; only the _scd40_loop thread calls this. The SCD40 produces a sample every ~5 s;
        the cache is only updated when a fresh sample was waiting. Returns False if the bus was busy (retry soon).

        Bus errors (CRC failures, NACKs) are retried a few times first, since on a noisy bus the next try usually works,
        and restarting the sensor over a single glitch would only delay its next sample. It is restarted when it keeps
        failing, or when it answers fine but has stopped producing samples for SCD40_NO_SAMPLE_RESET_S.
        """
        if self.scd40 is None:
            self._maybe_reinit_scd40()
            if self.scd40 is None:
                return True

        co2, last_exc = None, None
        for attempt in range(1, SCD40_READ_ATTEMPTS + 1):
            # Never wait forever for the shared bus
            if not self._i2c_lock.acquire(timeout=SCD40_LOCK_TIMEOUT_S):
                now = time.monotonic()
                if now - self._last_scd40_lock_warn >= 60:
                    self._last_scd40_lock_warn = now
                    logger.warning("SCD40: the I2C bus was busy for %.0f s (held by %s) -- will retry in %.0f s",
                                   SCD40_LOCK_TIMEOUT_S, self._i2c_lock.describe_holder(), SCD40_BUSY_RETRY_S)
                if self._i2c_lock.held_for() > SCD40_STUCK_BUS_S:
                    # The holder is spinning on a bus lock that leaked, so freeing that lets it carry on and finish.
                    logger.error("I2C bus held for %.0f s (%s) -- forcing the stuck bus lock free",
                                 self._i2c_lock.held_for(), self._i2c_lock.describe_holder())
                    self._heal_bus_lock()
                return False
            try:
                try:
                    self._mux_deselect_all()   # nothing behind the multiplexer may be connected while we talk to the SCD40
                    # Only touch .CO2 when a fresh sample is waiting: the driver otherwise hands back its old cached
                    # value forever, which would hide an SCD40 that has stopped measuring. This thread is the only
                    # reader, so checking data_ready here is safe.
                    co2 = self.scd40.CO2 if self.scd40.data_ready else None
                    last_exc = None
                finally:
                    self._i2c_lock.release()
            except Exception as exc:
                last_exc = exc
                if attempt < SCD40_READ_ATTEMPTS:
                    time.sleep(SCD40_RETRY_GAP_S)   # outside the lock, so the heartbeat sensors can use the bus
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
                self._last_scd40_reinit_attempt = float("-inf")   # let the first retry happen immediately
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
            pass   # a couple of empty reads in a row is not enough evidence to restart it
        elif now - self._scd40_not_ready_since > SCD40_NO_SAMPLE_RESET_S:
            # It answers on I2C but keeps having no sample, which is what happens after it loses power (it comes back
            # idle). Starting it again restores the periodic measurement. Only counted while reads succeed, so bus
            # errors alone never cause this restart.
            logger.warning("SCD40 has produced no new sample for %.0f s -- restarting it", SCD40_NO_SAMPLE_RESET_S)
            self.scd40 = None
            self._scd40_not_ready_since = None
            self._scd40_empty_reads = 0
            self._last_scd40_reinit_attempt = float("-inf")   # let the first retry happen immediately
            self._maybe_reinit_scd40()
        return True

    def _scd40_loop(self):
        """Background thread: reads the SCD40 every SCD40_POLL_INTERVAL_S and keeps the cache fresh."""
        while not self._scd40_stop.is_set():
            if self._co2_cal_request is not None:
                self._run_co2_calibration()
            bus_free = True
            try:
                bus_free = self._read_co2_once() is not False
            except Exception:
                logger.exception("SCD40 poll failed")
            self._scd40_last_cycle = time.monotonic()
            # Look again soon (instead of waiting a whole interval) if the bus was busy, or right after a (re)start
            # when the first sample (~5 s) has not arrived yet.
            first_sample_pending = self._last_co2_ts < self._scd40_init_ts
            if not bus_free:
                wait_s = SCD40_BUSY_RETRY_S
            elif first_sample_pending:
                wait_s = 6.0
            else:
                wait_s = SCD40_POLL_INTERVAL_S
            # Wait in short slices so a calibration request is picked up within a second instead of after a whole interval.
            deadline = time.monotonic() + wait_s
            while not self._scd40_stop.is_set() and self._co2_cal_request is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._scd40_stop.wait(min(1.0, remaining))

    def _co2_cal_precheck(self, target_ppm=None):
        """
        (ok, reason, stats): whether a forced recalibration would be accepted right now. The readings of the last few
        minutes must all come from this run of the sensor and sit close together, i.e. the sensor has been in steady air.
        """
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
        """Whether the SCD40 is ready to be calibrated, the numbers behind that, and the result of the last attempt."""
        ok, reason, stats = self._co2_cal_precheck()
        status = {"ready": ok, "reason": reason, "last": self._co2_cal_result}
        status.update(stats)
        return status

    def calibrate_co2(self, target_ppm, wait_s=30.0):
        """
        Forced recalibration of the SCD40 against a reference meter that reads target_ppm in the same air right now,
        without stopping the app. The SCD40 thread (the only code that talks to the sensor) applies it, which takes
        about 2 s with the I2C bus held, so the heartbeat sensors may log one overflow. CO2 readings resume ~10 s later.
        Returns (ok, message). Raises ValueError for a target that is not a whole number in SCD40_CAL_TARGET_RANGE.
        """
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
        """Runs on the SCD40 thread: applies a pending calibration request, then restarts the periodic measurement."""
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
                    self.scd40.force_calibration(target)   # raises RuntimeError if the sensor rejects it
                finally:
                    try:
                        self.scd40.start_periodic_measurement()
                    except Exception:
                        restart_failed = True
                        logger.exception("SCD40 could not be restarted after calibration")
            finally:
                self._i2c_lock.release()
            if restart_failed:
                self.scd40 = None   # the reader re-initialises it: measuring again, auto-calibration off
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
        """
        Latest SCD40 CO2 in ppm from the reader thread's cache, or None if there has been no good reading for
        SCD40_MAX_STALE_S. Never touches the I2C bus, so it is cheap and safe to call from any thread.
        """
        now = time.monotonic()
        if self._last_co2 is not None and now - self._last_co2_ts < SCD40_MAX_STALE_S:
            #return int(1.1376 * self._last_co2 - 189.9)
            # return self._last_co2
            #return int(0.0006 * self._last_co2**2 - 0.273 * self._last_co2 + 459.88) 
            return int(254.82 * math.exp(0.0011 * self._last_co2))
        # No fresh value: if the reader thread has not even finished a cycle lately, one of its I2C calls is hung
        if now - self._scd40_last_cycle > SCD40_POLL_INTERVAL_S + 30 and now - self._last_scd40_hang_warn >= 60:
            self._last_scd40_hang_warn = now
            logger.error("SCD40 reader thread has not finished a read in %.0f s -- an I2C call is probably hung "
                         "(check the SCD40/I2C wiring and power)", now - self._scd40_last_cycle)
        return None

    def get_heartbeat(self, egg_id):
        """
        Latest raw IR value for an egg in [0, 7] as seen by the heartbeat thread; 0 if the id is out of range or the
        sensor is unavailable. Served from the heartbeat state: reading the chip here would consume FIFO samples the
        spectral detector needs.
        """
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
                # One sample per finished analysis (spec.snr otherwise repeats until the next one, every 3 s)
                lst = self._cal_samples[egg_id]
                if spec.analyses > 0 and spec.analyses != self._cal_last_analysis.get(egg_id) \
                        and len(lst) < CAL_MAX_SAMPLES:
                    self._cal_last_analysis[egg_id] = spec.analyses
                    lst.append(spec.snr)

    def _reset_all_heartbeats(self, reset_beat_counts=False):
        """Detectors, live state, AGC and LED current of every egg back to power-on defaults."""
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
        """
        Discard learned calibration and return every heartbeat sensor to power-on state (factory
        threshold, saved file deleted, detectors/beat counts/AGC cleared, default LED current).
        """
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
        """Returns a reason string if the egg lists can't be calibrated with, else None."""
        labelled = live_eggs + dead_eggs
        if not live_eggs or not dead_eggs or len(set(labelled)) != len(labelled):
            return "need at least one live and one dead egg, no overlap"
        for e in labelled:
            if self.heartbeat_sensors[e] is None:
                return "egg %s has no mounted sensor" % e
        return None

    def start_heartbeat_calibration(self, live_eggs, dead_eggs):
        """
        Validate the egg ids and run calibrate_heartbeat() on a background thread (~settle + measure seconds).
        Returns (True, None) when started, else (False, reason). Safe against two overlapping requests.
        """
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

    def calibrate_heartbeat(self, live_eggs, dead_eggs, settle_s=CAL_SETTLE_S,
                            measure_s=CAL_MEASURE_S, settle_max_s=CAL_SETTLE_MAX_S):
        """
        Learn HB_SNR_THRESHOLD from eggs of known state. Blocking (~settle_s + measure_s); use
        start_heartbeat_calibration() to run it in a thread.

          live_eggs: ids known to have a heartbeat (e.g. [1, 4])
          dead_eggs: ids holding something with no heartbeat (e.g. [2, 6])

        All labelled eggs must be in place. The detectors and LED levels are reset and the AGC gets at least settle_s
        to reach its working LED level. Measuring only starts once every labelled egg has a clean spectral window (the
        window is dropped on each LED step, so this means the AGC has stopped), waiting at most settle_max_s. Then the
        spectral SNR of each egg is sampled, one value per finished analysis, for measure_s. The threshold goes at the geometric mean between the strongest dead SNR (95th percentile) and the
        weakest live SNR (25th percentile). If those overlap, or the result would fall below the noise floor,
        nothing changes: the thresholds and saved file stay exactly as they were, and the reason is returned.
        """
        try:
            live_eggs = [self._as_egg_id(e) for e in live_eggs]
            dead_eggs = [self._as_egg_id(e) for e in dead_eggs]
        except (TypeError, ValueError) as exc:
            return self._cal_fail(str(exc))
        labelled = live_eggs + dead_eggs
        reason = self._validate_cal_eggs(live_eggs, dead_eggs)
        if reason:
            return self._cal_fail(reason)

        # Fresh detector/AGC state, but the current calibration (and its file) is kept until a new one is proven,
        # so a failed run can never wipe a good one.
        self._reset_all_heartbeats()
        self.calibration_status = {"state": "settling", "seconds": settle_s}
        logger.info("Calibrating heartbeat: live=%s dead=%s", live_eggs, dead_eggs)
        if self._heartbeat_stop.wait(settle_s):
            return self._cal_fail("stopped")

        # Settled means every labelled egg has a full-length spectral window with no LED step in it (the window is
        # cleared on every AGC step) and has been analysed at least once. Until then the AGC is still ramping.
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
            os.replace(tmp, HEARTBEAT_CALIBRATION_FILE)   # atomic: a crash mid-write can't leave a torn file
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
        """Smoothed BPM for an egg, or None if no egg is detected or too few beats have been seen."""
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
        Running total of confirmed heartbeats per egg (length NUM_EGGS). Read-only, so multiple clients
        can poll it; a new beat shows up as a changed count.
        """
        with self._heartbeat_lock:
            return list(self._beat_counts)

    def get_and_clear_beat_flags(self):
        """
        True per egg that registered a new heartbeat since the last call, then clears the flags
        (a one-shot signal for the API).
        """
        with self._heartbeat_lock:
            flags = list(self._beat_flags)
            self._beat_flags = [False] * self.NUM_EGGS
        return flags

    def _measure_water_distance_cm(self):
        """Fire one HC-SR04 ping and return the distance in cm, or None on timeout (no echo)."""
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
        """
        Median of WATER_SAMPLES pings, in cm to the water surface; None if none got an echo.
        Caller holds _water_lock.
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
        """Piecewise-linear interpolation through WATER_CALIBRATION, clamped at the table's ends."""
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

    WATER_POLL_INTERVAL_S = 10.0   # how often the background thread pings the HC-SR04
    WATER_MAX_STALE_S     = 90.0   # serve the last good distance for at most this long, then None

    @contextlib.contextmanager
    def _quiet_onewire(self, timeout=1.5):
        """
        Holds the 1-Wire lock around a bit-banged read (DHT22, HC-SR04) so the DS18B20 thread, which now polls almost
        continuously, is not mid-transfer while a timing sensitive read runs. Best effort: if the 1-Wire thread is stuck
        (e.g. reloading its kernel modules) the read goes ahead after `timeout` rather than blocking. Lock order is
        _dht_lock, then _onewire_lock, then _water_lock; nothing takes them the other way round.
        """
        got = self._onewire_lock.acquire(timeout=timeout)
        try:
            yield got
        finally:
            if got:
                self._onewire_lock.release()

    def _ping_water(self):
        """
        One median distance reading (cm), or None. Takes the DHT22 lock first so the HC-SR04 busy-wait never overlaps a
        bit-banged DHT22 read (both are CPU timing loops), and the 1-Wire lock so it does not overlap a DS18B20 transfer
        either. Lock order is always _dht_lock, _onewire_lock, then _water_lock.
        """
        with self._dht_lock:
            with self._quiet_onewire():
                with self._water_lock:
                    return self._read_water_distance_cm()

    def _water_loop(self):
        """Background thread: pings the HC-SR04 every WATER_POLL_INTERVAL_S and keeps the cache fresh."""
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
        """Last good distance in cm from the reader thread, or None (no sensor / no echo for WATER_MAX_STALE_S)."""
        if not self._water_sensor_ready:
            return None
        if self._last_water_ts == float("-inf"):
            self._water_first.wait(timeout=3.0)   # startup: let the first ping finish
        with self._water_cache_lock:
            if (self._last_water_distance is not None
                    and time.monotonic() - self._last_water_ts < self.WATER_MAX_STALE_S):
                return self._last_water_distance
        return None

    def get_water_ml(self):
        """
        Estimated water in ml (0 to ~900) from the cached ping, or None if the sensor isn't set up or has had no echo
        lately. Blind-zone distances read as full. Never pings, so it is cheap to call from any thread.
        """
        distance_cm = self._cached_water_distance()
        if distance_cm is None:
            return None
        if distance_cm < self.WATER_MIN_VALID_CM:
            return self.WATER_TANK_CAPACITY_ML
        return self._water_distance_to_ml(distance_cm)

    def _classify_water(self, distance_cm):
        """0 (LOW) if the surface is at or beyond WATER_LOW_CM, 2 (FULL) if >= WATER_FULL_ML, else 1 (OK)."""
        if distance_cm >= self.WATER_LOW_CM:
            return 0
        if distance_cm < self.WATER_MIN_VALID_CM:
            return 2   # blind zone reads as full
        if self._water_distance_to_ml(distance_cm) >= self.WATER_FULL_ML:
            return 2
        return 1

    def get_water(self):
        """
        Water level of the inverted bottle from the cached ping: 0 (LOW) once the water surface is WATER_LOW_CM or farther
        from the sensor, 2 (FULL) if volume >= WATER_FULL_ML, 1 (OK) otherwise, or None if the pins are not set up or
        no echo has come back for WATER_MAX_STALE_S. Never pings, so it is cheap to call from any thread.
        """
        distance_cm = self._cached_water_distance()
        if distance_cm is None:
            return None
        return self._classify_water(distance_cm)

    def get_water_debug(self):
        """
        Calibration helper: one fresh set of pings (raw, median distance, ml, level), served at
        /api/water/debug for filling in WATER_CALIBRATION.
        """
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
        """
        Seconds since each cached reading was last refreshed with a good value (None = never). The getters keep serving a
        cached value for a while after the sensor stops answering (so brief failures don't blank the display), so
        the dashboard uses these to show a sensor as offline long before the value itself expires.
        """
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
        """Stop background threads, stop periodic measurements, and release the I2C bus cleanly."""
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