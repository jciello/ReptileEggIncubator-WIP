"""
Reptile Incubator Monitor — Flask backend
Reads DHT22, MH-Z19B, float switch, and MAX30105 pulse sensors (via PCA9548A mux).
Serves live data and history via REST API. Uses SQLite for persistence.
"""

import logging
import sqlite3
import time
import threading
import collections
import statistics
from datetime import datetime, timedelta
from contextlib import contextmanager

from flask import Flask, jsonify, request, send_from_directory

# ---------------------------------------------------------------------------
# Hardware imports — stubbed when sensors are not connected
# ---------------------------------------------------------------------------
try:
    import board
    import adafruit_dht
    import RPi.GPIO as GPIO
    import mh_z19
    from smbus2 import SMBus
    SENSOR_MODE = True
except ImportError:
    SENSOR_MODE = False
    board = adafruit_dht = GPIO = mh_z19 = SMBus = None

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s  %(levelname)-8s  %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S",
)
log = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Database
# ---------------------------------------------------------------------------
DB_PATH        = "/home/turtlemaster/ReptileEggIncubator-WIP/incubator.db"
RETENTION_DAYS = 31


@contextmanager
def get_db():
    conn = sqlite3.connect(DB_PATH, timeout=10)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA journal_mode=WAL")
    try:
        yield conn
        conn.commit()
    except Exception:
        conn.rollback()
        raise
    finally:
        conn.close()


def init_db():
    with get_db() as conn:
        conn.executescript("""
            CREATE TABLE IF NOT EXISTS readings (
                id        INTEGER PRIMARY KEY AUTOINCREMENT,
                ts        TEXT    NOT NULL,
                temp      REAL,
                humidity  REAL,
                co2       INTEGER,
                water     TEXT
            );
            CREATE INDEX IF NOT EXISTS idx_readings_ts ON readings (ts);

            CREATE TABLE IF NOT EXISTS pulse_readings (
                id         INTEGER PRIMARY KEY AUTOINCREMENT,
                ts         TEXT    NOT NULL,
                channel    INTEGER NOT NULL,
                bpm        REAL,
                ir_raw     INTEGER,
                finger_on  INTEGER
            );
            CREATE INDEX IF NOT EXISTS idx_pulse_ts ON pulse_readings (ts);

            CREATE TABLE IF NOT EXISTS settings (
                key   TEXT PRIMARY KEY,
                value TEXT NOT NULL
            );

            INSERT OR IGNORE INTO settings (key, value) VALUES
                ('setpoint',    '28'),
                ('temp_min',    '24'),
                ('temp_max',    '32'),
                ('humidity_min','60'),
                ('humidity_max','80'),
                ('co2_max',     '2000');
        """)
    log.info("Database ready at %s", DB_PATH)


def write_reading(state: dict):
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO readings (ts, temp, humidity, co2, water) VALUES (?, ?, ?, ?, ?)",
                (
                    datetime.utcnow().isoformat(timespec="seconds"),
                    state.get("temp"),
                    state.get("humidity"),
                    state.get("co2"),
                    state.get("water"),
                ),
            )
    except Exception as exc:
        log.error("DB write error: %s", exc)


def write_pulse_reading(channel: int, bpm, ir_raw: int, finger_on: bool):
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO pulse_readings (ts, channel, bpm, ir_raw, finger_on) "
                "VALUES (?, ?, ?, ?, ?)",
                (
                    datetime.utcnow().isoformat(timespec="seconds"),
                    channel,
                    bpm,
                    ir_raw,
                    1 if finger_on else 0,
                ),
            )
    except Exception as exc:
        log.error("DB pulse write error: %s", exc)


def purge_old_readings():
    cutoff = (datetime.utcnow() - timedelta(days=RETENTION_DAYS)).isoformat()
    try:
        with get_db() as conn:
            r1 = conn.execute("DELETE FROM readings WHERE ts < ?", (cutoff,))
            r2 = conn.execute("DELETE FROM pulse_readings WHERE ts < ?", (cutoff,))
            if r1.rowcount or r2.rowcount:
                log.info("Purged %d env + %d pulse readings", r1.rowcount, r2.rowcount)
    except Exception as exc:
        log.error("DB purge error: %s", exc)


# ---------------------------------------------------------------------------
# MAX30105 pulse sensor integration (from newtest.py)
# ---------------------------------------------------------------------------
PCA9548A_ADDRESS = 0x70
MAX30105_ADDRESS = 0x57
MUX_CHANNELS     = (0, 1, 2)   # which PCA9548A channels have a sensor

REG_FIFO_WR_PTR     = 0x04
REG_FIFO_OVF_CTR    = 0x05
REG_FIFO_RD_PTR     = 0x06
REG_FIFO_DATA       = 0x07
REG_FIFO_CONFIG     = 0x08
REG_MODE_CONFIG     = 0x09
REG_SPO2_CONFIG     = 0x0A
REG_LED1_PA         = 0x0C
REG_LED2_PA         = 0x0D
REG_MULTI_LED_CTRL1 = 0x11
REG_PART_ID         = 0xFF

SLOT_RED = 0x01
SLOT_IR  = 0x02

SAMPLE_RATE_REG   = 0x00
SAMPLE_RATE_SPS   = 50
SAMPLE_PERIOD_SEC = 1.0 / SAMPLE_RATE_SPS
PULSE_WIDTH       = 0x03
ADC_RANGE         = 0x20
FIFO_AVG_SAMPLES  = 0x00

RED_LED_AMPLITUDE_DEFAULT = 0x1F
IR_LED_AMPLITUDE_DEFAULT  = 0x1F
LED_AMPLITUDE_MIN         = 0x04
LED_AMPLITUDE_MAX         = 0xFF

AGC_TARGET_DC    = 100000
AGC_DC_DEADBAND  = 15000
AGC_STEP         = 4
AGC_INTERVAL_SEC = 1.0

DC_ALPHA           = 0.02
LP1_ALPHA          = 0.35
LP2_ALPHA          = 0.35
ENVELOPE_DECAY     = 0.995
THRESHOLD_RATIO    = 0.5
MIN_AMPLITUDE      = 12
MIN_BPM            = 40
MAX_BPM            = 220
MIN_IBI_SEC        = 60.0 / MAX_BPM
MAX_IBI_SEC        = 60.0 / MIN_BPM
IBI_HISTORY_LEN    = 8
IBI_OUTLIER_FRAC   = 0.30
MIN_BEATS_FOR_BPM  = 3
FINGER_DC_THRESHOLD = 20000
MIN_PERFUSION_INDEX = 0.05


def _select_mux_channel(bus, channel: int):
    bus.write_byte(PCA9548A_ADDRESS, 1 << channel)
    time.sleep(0.001)


def _setup_max30105(bus, red_amp=RED_LED_AMPLITUDE_DEFAULT, ir_amp=IR_LED_AMPLITUDE_DEFAULT):
    bus.write_byte_data(MAX30105_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)
    part_id = bus.read_byte_data(MAX30105_ADDRESS, REG_PART_ID)
    if part_id != 0x15:
        raise OSError(f"Unexpected part ID 0x{part_id:02X} (expected 0x15)")
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_CONFIG, (FIFO_AVG_SAMPLES << 5) | 0x10 | 0x0F)
    bus.write_byte_data(MAX30105_ADDRESS, REG_MODE_CONFIG, 0x07)
    bus.write_byte_data(MAX30105_ADDRESS, REG_SPO2_CONFIG, ADC_RANGE | SAMPLE_RATE_REG | PULSE_WIDTH)
    bus.write_byte_data(MAX30105_ADDRESS, REG_MULTI_LED_CTRL1, (SLOT_IR << 4) | SLOT_RED)
    bus.write_byte_data(MAX30105_ADDRESS, REG_LED1_PA, red_amp)
    bus.write_byte_data(MAX30105_ADDRESS, REG_LED2_PA, ir_amp)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR,  0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR,  0x00)
    time.sleep(0.1)


def _get_num_samples(bus):
    wr = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR)
    rd = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR)
    return (wr - rd) % 32


def _read_all_samples(bus):
    num = _get_num_samples(bus)
    if num == 0:
        return []
    samples = []
    max_per_chunk = 5   # 5 * 6 = 30 bytes, safely under 32-byte i2c limit
    read = 0
    while read < num:
        to_read = min(max_per_chunk, num - read)
        try:
            raw = bus.read_i2c_block_data(MAX30105_ADDRESS, REG_FIFO_DATA, to_read * 6)
            for i in range(to_read):
                o = i * 6
                red = (raw[o]   << 16 | raw[o+1] << 8 | raw[o+2]) & 0x3FFFF
                ir  = (raw[o+3] << 16 | raw[o+4] << 8 | raw[o+5]) & 0x3FFFF
                samples.append((red, ir))
            read += to_read
        except OSError:
            break
    return samples


def _reset_fifo(bus):
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_WR_PTR,  0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_OVF_CTR, 0x00)
    bus.write_byte_data(MAX30105_ADDRESS, REG_FIFO_RD_PTR,  0x00)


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

    def finger_present(self, ir_raw):
        return ir_raw > FINGER_DC_THRESHOLD

    def update(self, ir_raw: int, t: float) -> bool:
        if not self.finger_present(ir_raw):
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


# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------
_state = {
    "temp":     28.0,
    "humidity": 65.0,
    "co2":      450,
    "water":    "OK",
}
_state_lock = threading.Lock()

# Pulse sensor state — one entry per MUX channel
# { channel: { "finger_on": bool, "bpm": float|None, "ir": int, "quality_ok": bool } }
_pulse_state = {
    ch: {"finger_on": False, "bpm": None, "ir": 0, "quality_ok": False}
    for ch in MUX_CHANNELS
}
# Tracks whether each channel currently has a responding sensor.
# Channels that fail to respond are dropped from /api/pulse entirely.
_pulse_connected = {ch: False for ch in MUX_CHANNELS}
_pulse_lock = threading.Lock()

# ---------------------------------------------------------------------------
# Hardware configuration
# ---------------------------------------------------------------------------
DHT_PIN   = None if not SENSOR_MODE else board.D4
FLOAT_PIN = 17

if SENSOR_MODE:
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(FLOAT_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
    dht_sensor = adafruit_dht.DHT22(DHT_PIN, use_pulseio=False)
    log.info("Sensor mode: HARDWARE")
else:
    dht_sensor = None
    log.warning("Sensor mode: STUB — returning simulated values")

# ---------------------------------------------------------------------------
# Background thread — env sensors
# ---------------------------------------------------------------------------
POLL_INTERVAL  = 5
PURGE_INTERVAL = 86400


def _read_sensors():
    new = {}
    if not SENSOR_MODE:
        import random
        with _state_lock:
            new["temp"]     = round(_state["temp"]     + random.uniform(-0.2, 0.2), 1)
            new["humidity"] = round(_state["humidity"] + random.uniform(-0.5, 0.5), 1)
            new["co2"]      = max(400, _state["co2"]   + random.randint(-10, 10))
            new["water"]    = "OK"
    else:
        try:
            temp = dht_sensor.temperature
            hum  = dht_sensor.humidity
            if temp is not None and hum is not None:
                new["temp"]     = round(float(temp), 1)
                new["humidity"] = round(float(hum),  1)
            else:
                log.warning("DHT22 returned None")
        except RuntimeError as exc:
            log.error("DHT22 read error: %s", exc)
        except Exception as exc:
            log.error("DHT22 unexpected error: %s", exc)
        try:
            result = mh_z19.read_all()
            if result and "co2" in result:
                new["co2"] = int(result["co2"])
        except Exception as exc:
            log.error("MH-Z19B error: %s", exc)
        try:
            new["water"] = "OK" if GPIO.input(FLOAT_PIN) else "LOW"
        except Exception as exc:
            log.error("Float switch error: %s", exc)

    with _state_lock:
        _state.update(new)
    with _state_lock:
        snapshot = dict(_state)
    write_reading(snapshot)


def _background_loop():
    last_purge = 0.0
    while True:
        _read_sensors()
        now = time.time()
        if now - last_purge >= PURGE_INTERVAL:
            purge_old_readings()
            last_purge = now
        time.sleep(POLL_INTERVAL)


# ---------------------------------------------------------------------------
# Background thread — MAX30105 pulse sensors
# ---------------------------------------------------------------------------
PULSE_DB_WRITE_INTERVAL = 5   # write pulse readings to DB every 5 s


def _pulse_sensor_loop():
    if not SENSOR_MODE:
        # Stub mode — simulate pulse data, all channels "connected"
        import random
        log.warning("Pulse sensors: STUB mode")
        with _pulse_lock:
            for ch in MUX_CHANNELS:
                _pulse_connected[ch] = True
        while True:
            with _pulse_lock:
                for ch in MUX_CHANNELS:
                    _pulse_state[ch] = {
                        "finger_on":  True,
                        "bpm":        round(60 + random.uniform(-5, 5), 1),
                        "ir":         random.randint(80000, 120000),
                        "quality_ok": True,
                    }
            time.sleep(5)
        return

    detectors     = {ch: PulseDetector() for ch in MUX_CHANNELS}
    ir_amps       = {ch: IR_LED_AMPLITUDE_DEFAULT  for ch in MUX_CHANNELS}
    red_amps      = {ch: RED_LED_AMPLITUDE_DEFAULT for ch in MUX_CHANNELS}
    last_agc      = {ch: 0.0 for ch in MUX_CHANNELS}
    last_db_write = 0.0
    RECONNECT_INTERVAL = 5.0   # seconds between reconnect attempts for a dropped channel
    last_reconnect_try = {ch: 0.0 for ch in MUX_CHANNELS}

    try:
        bus = SMBus(1)
    except Exception as exc:
        log.error("Cannot open I2C bus: %s", exc)
        return

    def _try_init_channel(ch):
        """Attempt to initialize a sensor on this channel. Returns True on success."""
        try:
            _select_mux_channel(bus, ch)
            _setup_max30105(bus, red_amps[ch], ir_amps[ch])
            return True
        except Exception:
            return False

    # Initial detection pass
    for ch in MUX_CHANNELS:
        ok = _try_init_channel(ch)
        with _pulse_lock:
            _pulse_connected[ch] = ok
        if ok:
            log.info("Pulse sensor ch%d initialized", ch)
        else:
            log.warning("Pulse sensor ch%d not detected — will retry", ch)

    log.info("Pulse sensor thread running")

    while True:
        now = time.time()

        for ch in MUX_CHANNELS:
            with _pulse_lock:
                connected = _pulse_connected[ch]

            # --- Not currently connected: retry periodically ---
            if not connected:
                if now - last_reconnect_try[ch] >= RECONNECT_INTERVAL:
                    last_reconnect_try[ch] = now
                    ok = _try_init_channel(ch)
                    if ok:
                        detectors[ch].reset()
                        with _pulse_lock:
                            _pulse_connected[ch] = True
                        log.info("Pulse sensor ch%d reconnected", ch)
                continue

            # --- Connected: try to poll it ---
            try:
                _select_mux_channel(bus, ch)

                ovf = bus.read_byte_data(MAX30105_ADDRESS, REG_FIFO_OVF_CTR)
                if ovf > 0:
                    _reset_fifo(bus)
                    detectors[ch].reset()
                    continue

                samples = _read_all_samples(bus)
                if not samples:
                    continue

                n = len(samples)
                latest_ir = samples[-1][1]

                for i, (red, ir) in enumerate(samples):
                    ts = now - (n - 1 - i) * SAMPLE_PERIOD_SEC
                    detectors[ch].update(ir, ts)

                bpm        = detectors[ch].bpm()
                finger_on  = detectors[ch].finger_present(latest_ir)
                quality_ok = detectors[ch].signal_quality_ok()

                with _pulse_lock:
                    _pulse_state[ch] = {
                        "finger_on":  finger_on,
                        "bpm":        round(bpm, 1) if bpm else None,
                        "ir":         latest_ir,
                        "quality_ok": quality_ok,
                    }

                # AGC
                if now - last_agc[ch] >= AGC_INTERVAL_SEC:
                    last_agc[ch] = now
                    dc = detectors[ch].dc
                    if dc is not None:
                        if dc > AGC_TARGET_DC + AGC_DC_DEADBAND and ir_amps[ch] > LED_AMPLITUDE_MIN:
                            ir_amps[ch]  = max(LED_AMPLITUDE_MIN, ir_amps[ch]  - AGC_STEP)
                            red_amps[ch] = max(LED_AMPLITUDE_MIN, red_amps[ch] - AGC_STEP)
                            _select_mux_channel(bus, ch)
                            bus.write_byte_data(MAX30105_ADDRESS, REG_LED1_PA, red_amps[ch])
                            bus.write_byte_data(MAX30105_ADDRESS, REG_LED2_PA, ir_amps[ch])
                        elif dc < AGC_TARGET_DC - AGC_DC_DEADBAND and ir_amps[ch] < LED_AMPLITUDE_MAX:
                            ir_amps[ch]  = min(LED_AMPLITUDE_MAX, ir_amps[ch]  + AGC_STEP)
                            red_amps[ch] = min(LED_AMPLITUDE_MAX, red_amps[ch] + AGC_STEP)
                            _select_mux_channel(bus, ch)
                            bus.write_byte_data(MAX30105_ADDRESS, REG_LED1_PA, red_amps[ch])
                            bus.write_byte_data(MAX30105_ADDRESS, REG_LED2_PA, ir_amps[ch])

            except OSError as exc:
                # Sensor stopped responding — mark disconnected, will retry above
                log.warning("Pulse sensor ch%d lost connection: %s", ch, exc)
                with _pulse_lock:
                    _pulse_connected[ch] = False
                detectors[ch].reset()
            except Exception as exc:
                log.error("Pulse sensor ch%d poll error: %s", ch, exc)


        # Write pulse readings to DB every 5 s — connected channels only
        if now - last_db_write >= PULSE_DB_WRITE_INTERVAL:
            last_db_write = now
            with _pulse_lock:
                snap      = dict(_pulse_state)
                connected = dict(_pulse_connected)
            for ch, ps in snap.items():
                if connected.get(ch):
                    write_pulse_reading(ch, ps["bpm"], ps["ir"], ps["finger_on"])

        time.sleep(0.005)


# ---------------------------------------------------------------------------
# Startup
# ---------------------------------------------------------------------------
init_db()

_env_thread = threading.Thread(target=_background_loop, daemon=True)
_env_thread.start()
log.info("Environment sensor thread started")

_pulse_thread = threading.Thread(target=_pulse_sensor_loop, daemon=True)
_pulse_thread.start()
log.info("Pulse sensor thread started")

# ---------------------------------------------------------------------------
# Flask app
# ---------------------------------------------------------------------------
app = Flask(__name__, static_folder=".", static_url_path="")


@app.route("/")
def index():
    return send_from_directory(".", "code.html")


@app.route("/api/data")
def api_data():
    with _state_lock:
        snapshot = dict(_state)
    return jsonify(snapshot)


@app.route("/api/pulse")
def api_pulse():
    """
    Live pulse sensor state — only for channels with a currently-responding
    sensor. Disconnecting a sensor removes it from this list within one
    reconnect-check cycle.
    Returns: { "sensors": [ { "channel": 0, "finger_on": bool, "bpm": float|null,
                               "ir": int, "quality_ok": bool }, ... ] }
    """
    with _pulse_lock:
        snap      = dict(_pulse_state)
        connected = dict(_pulse_connected)
    sensors = [
        {
            "channel":    ch,
            "finger_on":  snap[ch]["finger_on"],
            "bpm":        snap[ch]["bpm"],
            "ir":         snap[ch]["ir"],
            "quality_ok": snap[ch]["quality_ok"],
        }
        for ch in sorted(snap.keys())
        if connected.get(ch)
    ]
    return jsonify({"sensors": sensors})



@app.route("/api/history")
def api_history():
    try:
        hours = min(int(request.args.get("hours", 24)), 744)
    except ValueError:
        hours = 24
    cutoff = (datetime.utcnow() - timedelta(hours=hours)).isoformat()
    try:
        with get_db() as conn:
            rows = conn.execute(
                "SELECT ts, temp, humidity, co2, water FROM readings "
                "WHERE ts >= ? ORDER BY ts ASC", (cutoff,)
            ).fetchall()
    except Exception as exc:
        log.error("DB history error: %s", exc)
        return jsonify({"points": []}), 500
    total = len(rows)
    if total > 200:
        rows = [rows[int(i * total / 200)] for i in range(200)]
    return jsonify({"points": [
        {"ts": r["ts"], "temp": r["temp"], "humidity": r["humidity"],
         "co2": r["co2"], "water": r["water"]} for r in rows
    ]})


@app.route("/api/settings", methods=["GET"])
def get_settings():
    try:
        with get_db() as conn:
            rows = conn.execute("SELECT key, value FROM settings").fetchall()
        return jsonify({r["key"]: r["value"] for r in rows})
    except Exception as exc:
        log.error("DB settings read error: %s", exc)
        return jsonify({}), 500


@app.route("/api/settings", methods=["POST"])
def save_settings():
    data = request.get_json(silent=True)
    if not data:
        return jsonify({"error": "invalid JSON"}), 400
    allowed = {"setpoint", "temp_min", "temp_max", "humidity_min", "humidity_max", "co2_max"}
    try:
        with get_db() as conn:
            for key, value in data.items():
                if key in allowed:
                    conn.execute(
                        "INSERT INTO settings (key, value) VALUES (?, ?) "
                        "ON CONFLICT(key) DO UPDATE SET value=excluded.value",
                        (key, str(value)),
                    )
        return jsonify({"ok": True})
    except Exception as exc:
        log.error("DB settings write error: %s", exc)
        return jsonify({"error": str(exc)}), 500


if __name__ == "__main__":
    log.info("Starting Incubator Monitor on http://0.0.0.0:5000")
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)