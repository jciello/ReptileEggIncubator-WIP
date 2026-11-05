"""
Reptile Incubator Monitor — Flask backend
Delegates all hardware access (DS18B20, DHT22, SCD40, HC-SR04 water level
sensor, 8x MAX30105 heartbeat sensors) to the Sensor class in sensor.py.
Serves live data and history via REST API. Uses SQLite for persistence.
"""

import atexit
import logging
import math
import os
import signal
import sqlite3
import subprocess
import threading
import time
from contextlib import contextmanager
from datetime import datetime, timedelta, timezone

from flask import Flask, jsonify, request, send_from_directory

from sensor import Sensor
from control import Control

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s  %(levelname)-8s  %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S",
)
log = logging.getLogger(__name__)


def _utcnow():
    """Naive UTC datetime -- same values/format as the deprecated datetime.utcnow()."""
    return datetime.now(timezone.utc).replace(tzinfo=None)

# ---------------------------------------------------------------------------
# Database
# ---------------------------------------------------------------------------
BASE_DIR       = os.path.dirname(os.path.abspath(__file__))
DB_PATH        = os.environ.get("INCUBATOR_DB", os.path.join(BASE_DIR, "incubator.db"))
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
                water     TEXT,
                eggs_alive INTEGER   -- eggs with a recent heartbeat (NULL = no heartbeat sensors)
            );
            CREATE INDEX IF NOT EXISTS idx_readings_ts ON readings (ts);

            CREATE TABLE IF NOT EXISTS pulse_readings (
                id         INTEGER PRIMARY KEY AUTOINCREMENT,
                ts         TEXT    NOT NULL,
                channel    INTEGER NOT NULL,  -- egg_id (0-7)
                bpm        REAL,
                ir_raw     INTEGER,
                finger_on  INTEGER            -- 1 if an egg is detected on the sensor
            );
            CREATE INDEX IF NOT EXISTS idx_pulse_ts ON pulse_readings (ts);

            CREATE TABLE IF NOT EXISTS settings (
                key   TEXT PRIMARY KEY,
                value TEXT NOT NULL
            );

            INSERT OR IGNORE INTO settings (key, value) VALUES
                ('species',     'Turtles'),
                ('setpoint',    '28'),
                ('temp_min',    '24'),
                ('temp_max',    '32'),
                ('humidity_min','60'),
                ('humidity_max','80'),
                ('co2_max',     '2000');
        """)
        # Databases created before eggs_alive existed: add the column in
        # place. Old rows keep NULL (shown as "-" in the data log).
        cols = {row[1] for row in conn.execute("PRAGMA table_info(readings)")}
        if "eggs_alive" not in cols:
            conn.execute("ALTER TABLE readings ADD COLUMN eggs_alive INTEGER")
    log.info("Database ready at %s", DB_PATH)


def write_reading(state: dict):
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO readings (ts, temp, humidity, co2, water, eggs_alive) "
                "VALUES (?, ?, ?, ?, ?, ?)",
                (
                    _utcnow().isoformat(timespec="seconds"),
                    state.get("temp"),
                    state.get("humidity"),
                    state.get("co2"),
                    state.get("water"),
                    state.get("eggs_alive"),
                ),
            )
    except Exception as exc:
        log.error("DB write error: %s", exc)


def write_pulse_reading(egg_id: int, bpm, ir_raw: int, present: bool):
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO pulse_readings (ts, channel, bpm, ir_raw, finger_on) "
                "VALUES (?, ?, ?, ?, ?)",
                (
                    _utcnow().isoformat(timespec="seconds"),
                    egg_id,
                    bpm,
                    ir_raw,
                    1 if present else 0,
                ),
            )
    except Exception as exc:
        log.error("DB pulse write error: %s", exc)


def purge_old_readings():
    cutoff = (_utcnow() - timedelta(days=RETENTION_DAYS)).isoformat()
    try:
        with get_db() as conn:
            r1 = conn.execute("DELETE FROM readings WHERE ts < ?", (cutoff,))
            r2 = conn.execute("DELETE FROM pulse_readings WHERE ts < ?", (cutoff,))
            if r1.rowcount or r2.rowcount:
                log.info("Purged %d env + %d pulse readings", r1.rowcount, r2.rowcount)
    except Exception as exc:
        log.error("DB purge error: %s", exc)


# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------
_state = {
    "temp":     None,
    "humidity": None,
    "co2":      None,
    "water":    None,
}
_state_lock = threading.Lock()

# ---------------------------------------------------------------------------
# Hardware
# ---------------------------------------------------------------------------
sensor = Sensor()

# Reuses `sensor` rather than letting Control create its own -- Sensor's
# constructor sets up a DHT22 pin, an I2C bus, and heartbeat threads, so
# two separate instances would fight over the same physical hardware.
# Real target/limits get applied further down, once init_db() has run and
# whatever's already saved in Settings can be loaded.
control = Control(sensor=sensor)
# Control doesn't own the shared Sensor, so nothing else would stop its threads,
# cut DHT22 power, or stop the SCD40 on exit. atexit runs last-registered
# first, so this (registered before control.cleanup) runs AFTER Control has
# shut the actuators down.
atexit.register(sensor.cleanup)

# ---------------------------------------------------------------------------
# Background thread — env + pulse polling
# ---------------------------------------------------------------------------
ENV_POLL_INTERVAL       = 60  # temp / humidity / CO2 / water: read + log once a minute
LOOP_TICK               = 1   # how often the loop wakes to check which job is due
PURGE_INTERVAL          = 86400
PULSE_DB_WRITE_INTERVAL = 5   # write pulse readings to DB every 5 s
# An egg counts as "alive" if its heartbeat sensor confirmed a heartbeat
# (egg detected AND a BPM value) within the last EGG_ALIVE_HOLD_S seconds.
# Heartbeat detection through a shell flickers on and off, so judging by a
# single instant would make the count jump around.
EGG_ALIVE_HOLD_S        = 60


_WATER_STATUS_BY_LEVEL = {0: "LOW", 1: "OK", 2: "FULL"}


def _read_with_retries(getter, attempts, delay_s):
    """Calls getter() until it returns a non-None value, up to `attempts` times."""
    value = None
    for i in range(attempts):
        value = getter()
        if value is not None:
            return value
        if i < attempts - 1:
            time.sleep(delay_s)
    return value


def _read_sensors():
    """Pulls a fresh snapshot from the DS18B20 / DHT22 / SCD40 via Sensor.

    Each Sensor getter now returns None when there's no real reading
    available (sensor not wired up / read failed), instead of a fake 0.0.
    That None is passed straight through here so the frontend can tell
    "no sensor" apart from a genuine reading of zero, and light the
    connection LEDs accordingly.
    """
    water_level = sensor.get_water()
    # get_water() reads the HC-SR04 distance sensor live and returns one
    # of three states: 0 = at/beyond the low-water threshold ("LOW"),
    # 1 = within normal range ("OK"), 2 = at/within the full threshold
    # ("FULL"). None = no echo received / GPIO pins never set up ("no
    # sensor").
    water_status = _WATER_STATUS_BY_LEVEL.get(water_level) if water_level is not None else None

    # With only one poll a minute there's no "try again in 5 s" any more, and
    # the DHT22 (checksum errors) and SCD40 (sample not ready yet) both fail
    # an occasional single read. Retry a few times within this poll.
    new = {
        "temp":     sensor.get_temperature(),
        # get_humidity() only serves the DHT22 background thread's cache, so
        # retrying it can't produce a new value -- it just stalled this loop
        # for ~7 s whenever the sensor was down. get_co2() can still fail
        # on a single I2C read, so it keeps a short retry.
        "humidity": sensor.get_humidity(),
        "co2":      _read_with_retries(sensor.get_co2, attempts=3, delay_s=1.0),
        "water":    water_status,
    }
    with _state_lock:
        _state.update(new)
        snapshot = dict(_state)
    return snapshot


def _write_pulse_readings():
    """Persists the current heartbeat status of every mounted egg sensor."""
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        status = sensor.get_heartbeat_status(egg_id)
        if status is None:
            continue
        write_pulse_reading(egg_id, status["bpm"], status["ir"], status["present"])


_last_heartbeat_seen = {}   # egg_id -> time.time() of its last confirmed heartbeat


def _count_eggs_alive():
    """
    Number of eggs with a heartbeat seen in the last EGG_ALIVE_HOLD_S
    seconds, or None when no heartbeat sensor is mounted (so the data log
    shows "-" instead of a misleading 0).
    """
    now = time.time()
    mounted = 0
    alive = 0
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        mounted += 1
        status = sensor.get_heartbeat_status(egg_id)
        if status and status["present"] and status["bpm"]:
            _last_heartbeat_seen[egg_id] = now
        if now - _last_heartbeat_seen.get(egg_id, 0.0) <= EGG_ALIVE_HOLD_S:
            alive += 1
    return alive if mounted else None


def _background_loop():
    last_env = 0.0
    last_purge = 0.0
    last_pulse_write = 0.0
    while True:
        now = time.time()

        # Everything except the heartbeat sensors: one reading per minute.
        if now - last_env >= ENV_POLL_INTERVAL:
            last_env = now
            snapshot = _read_sensors()
            snapshot["eggs_alive"] = _count_eggs_alive()
            write_reading(snapshot)

        # Heartbeat sensors keep their own, faster cadence.
        if now - last_pulse_write >= PULSE_DB_WRITE_INTERVAL:
            last_pulse_write = now
            _write_pulse_readings()

        if now - last_purge >= PURGE_INTERVAL:
            purge_old_readings()
            last_purge = now

        time.sleep(LOOP_TICK)


# ---------------------------------------------------------------------------
# Startup
# ---------------------------------------------------------------------------
init_db()


def _load_persisted_settings():
    """Reads the settings table into a plain dict, or {} on any failure."""
    try:
        with get_db() as conn:
            rows = conn.execute("SELECT key, value FROM settings").fetchall()
        return {r["key"]: r["value"] for r in rows}
    except Exception:
        log.exception("Failed to read persisted settings")
        return {}


def _parse_optional_float(value):
    """
    Converts a settings value to float, treating None or an empty/blank
    string as "not configured" (None) rather than a parse error --
    humidity_min, humidity_max, and co2_max are all optional (Control's
    own convention: None disables that particular check), unlike
    temp_min/temp_max which Control always requires a real value for.
    """
    if value is None:
        return None
    if isinstance(value, str) and value.strip() == "":
        return None
    return float(value)


# Seed the live Control instance with whatever's already saved in Settings
# (falls back to Control's own class defaults if nothing's been saved
# yet) -- without this it would silently keep targeting its hardcoded
# 22.0C/[0,50] default forever, ignoring anything set from the dashboard
# before the app was last restarted.
_settings = _load_persisted_settings()
try:
    control.set_temperature_limits(
        float(_settings.get("temp_min", control.temp_min)),
        float(_settings.get("temp_max", control.temp_max)),
    )
except (TypeError, ValueError):
    log.exception("Saved temp_min/temp_max are invalid -- keeping Control's default range")
# Separate from the limits above so a bad range can't also throw away the setpoint.
try:
    control.change_temp(float(_settings.get("setpoint", control.target_temperature)))
except (TypeError, ValueError):
    log.exception("Saved setpoint is invalid -- keeping Control's default target")

# Same idea for humidity_min/humidity_max (drives the water valve's
# humidity-burst logic and the exhaust fans) and co2_max (exhaust fans)
# -- previously only temp made it into the live Control loop, so a
# saved humidity/CO2 range only ever affected the gauge coloring, not
# what actually triggers the fans/valve, until the app was restarted.
try:
    control.set_humidity_limits(
        _parse_optional_float(_settings.get("humidity_min")),
        _parse_optional_float(_settings.get("humidity_max")),
    )
except (TypeError, ValueError):
    log.exception("Failed to apply persisted humidity limits to Control -- using its defaults")

try:
    control.set_co2_limits(_parse_optional_float(_settings.get("co2_max")))
except (TypeError, ValueError):
    log.exception("Failed to apply persisted CO2 limit to Control -- using its default")

control.start()
atexit.register(control.cleanup)  # de-energize the Peltier + release GPIO on shutdown

# atexit does NOT run on SIGTERM/SIGHUP (systemctl stop, kill, closing the
# SSH session) -- Python just dies. Turn those signals into a normal exit so
# control.cleanup() runs and the vent servo gets closed.
def _handle_exit_signal(signum, frame):
    log.info("Received signal %s -- shutting down", signum)
    raise SystemExit(0)

for _sig in (signal.SIGTERM, signal.SIGHUP):
    try:
        signal.signal(_sig, _handle_exit_signal)
    except ValueError:  # not in the main thread (e.g. some WSGI servers)
        pass

_env_thread = threading.Thread(target=_background_loop, daemon=True)
_env_thread.start()
log.info("Sensor polling thread started")

# ---------------------------------------------------------------------------
# Flask app
# ---------------------------------------------------------------------------
# static_folder=None: the two pages are served by explicit routes below. The old
# static_folder="." / static_url_path="" exposed every file in this directory
# (sensor.py, app.py, incubator.db, heartbeat_calibration.json) over HTTP.
app = Flask(__name__, static_folder=None)


@app.route("/")
def index():
    return send_from_directory(BASE_DIR, "code.html")


@app.route("/log")
def data_log_page():
    return send_from_directory(BASE_DIR, "datalog.html")


@app.route("/api/data")
def api_data():
    with _state_lock:
        snapshot = dict(_state)
    return jsonify(snapshot)


@app.route("/api/pulse")
def api_pulse():
    """
    Live heartbeat sensor state — only for eggs with a currently-mounted
    MAX30105 sensor (i.e. it initialized successfully at startup).

    Field names match the dashboard's existing JS contract (code.html
    expects "channel", "finger_on", "beat" — carried over from the earlier
    fingertip-sensor version of this API):

    Returns: { "sensors": [ { "channel": 0, "finger_on": bool, "bpm": float|null,
                               "ir": int, "quality_ok": bool, "beat_seq": int }, ... ] }

    "beat_seq" is a running count of confirmed heartbeats for that egg. Each
    dashboard remembers the last value it saw and flashes the egg icon green
    whenever it changes. (It used to be a one-shot "beat" flag that was
    cleared on read, which meant only one open dashboard ever saw the flash.)
    """
    beat_counts = sensor.get_beat_counts()

    sensors = []
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        status = sensor.get_heartbeat_status(egg_id)
        if status is None:
            continue
        sensors.append({
            "channel":    egg_id,
            "finger_on":  status["present"],
            "bpm":        status["bpm"],
            "ir":         status["ir"],
            "quality_ok": status["quality_ok"],
            "snr":        status.get("snr"),
            "peak_bpm":   status.get("peak_bpm"),
            "buf_s": status.get("buf_s"),
            "poll_hz": status.get("poll_hz"),
            "overflows": status.get("overflows"),
            "gap_filled_pct": status.get("gap_filled_pct"),
            "beat_seq":   beat_counts[egg_id],
        })
    return jsonify({"sensors": sensors})


@app.route("/api/heartbeat/reset", methods=["POST"])
def api_heartbeat_reset():
    """Reset heartbeat calibration: factory thresholds, LEDs, detectors, beat counts."""
    sensor.reset_heartbeat_calibration()
    return jsonify(sensor.calibration_status)


@app.route("/api/heartbeat/calibrate", methods=["GET", "POST"])
def api_heartbeat_calibrate():
    """
    POST {"live": [1, 4], "dead": [2, 6]} starts a ~90 s calibration in the
    background (eggs must be in place). GET returns its progress / result.
    """
    if request.method == "POST":
        if sensor.calibration_status.get("state") in ("settling", "measuring"):
            return jsonify({"error": "calibration already running"}), 409
        body = request.get_json(silent=True) or {}
        live, dead = body.get("live", [1, 4]), body.get("dead", [2, 6])
        threading.Thread(
            target=sensor.calibrate_heartbeat, args=(live, dead), daemon=True
        ).start()
        return jsonify({"started": True, "live": live, "dead": dead})
    return jsonify(sensor.calibration_status)


@app.route("/api/water/debug")
def api_water_debug():
    """Raw HC-SR04 distance + estimated ml, for calibrating Sensor.WATER_CALIBRATION."""
    return jsonify(sensor.get_water_debug())


HISTORY_DEFAULT_HOURS  = 24           # show the last 24 hours by default
HISTORY_MAX_HOURS      = 24           # graph is capped at 24 hours of retention
HISTORY_BUCKET_SECONDS = 300          # 5 minutes -- one aggregated point per bucket


@app.route("/api/history")
def api_history():
    try:
        hours = min(int(request.args.get("hours", HISTORY_DEFAULT_HOURS)), HISTORY_MAX_HOURS)
    except ValueError:
        hours = HISTORY_DEFAULT_HOURS
    cutoff = (_utcnow() - timedelta(hours=hours)).isoformat()
    try:
        with get_db() as conn:
            # Readings land in the DB once a minute (ENV_POLL_INTERVAL), or
            # every 5s in older rows from before that change. Bucket them
            # into fixed 5-minute windows and average each bucket: one point
            # every 5 minutes, over the last 24 hours by default, regardless
            # of how many rows exist.
            # `water` is a categorical string ("OK"/"LOW"/"FULL"), not
            # something you can average, and the graph doesn't currently
            # plot it, so it's left out of the aggregated response.
            rows = conn.execute(
                """
                SELECT
                    strftime(
                        '%Y-%m-%dT%H:%M:%S',
                        (CAST(strftime('%s', ts) AS INTEGER) / ?) * ?,
                        'unixepoch'
                    ) AS bucket_ts,
                    AVG(temp)     AS temp,
                    AVG(humidity) AS humidity,
                    AVG(co2)      AS co2
                FROM readings
                WHERE ts >= ?
                GROUP BY bucket_ts
                ORDER BY bucket_ts ASC
                """,
                (HISTORY_BUCKET_SECONDS, HISTORY_BUCKET_SECONDS, cutoff),
            ).fetchall()
    except Exception as exc:
        log.error("DB history error: %s", exc)
        return jsonify({"points": []}), 500
    return jsonify({"points": [
        {"ts": r["bucket_ts"], "temp": r["temp"], "humidity": r["humidity"],
         "co2": r["co2"]} for r in rows
    ]})


LOG_MAX_HOURS = 24 * RETENTION_DAYS   # matches how long rows are kept
LOG_MAX_ROWS  = 20000                 # cap per request so the page/PDF stay usable
LOG_BUCKETS   = {60, 300, 3600}       # averaged per N seconds -- no raw (un-bucketed) rows


@app.route("/api/log")
def api_log():
    """
    Bucket-averaged rows for the Data Log page (there is no raw/un-bucketed mode).

    Query params:
      table   "env" (readings) or "pulse" (pulse_readings)   default "env"
      hours   look-back window, capped at LOG_MAX_HOURS       default 1
      bucket  60 | 300 | 3600 seconds                          default 60
      channel optional egg id filter (pulse table only)

    Returns newest-first: { "rows": [...], "truncated": bool }
    """
    table = request.args.get("table", "env")
    try:
        hours = max(1, min(int(request.args.get("hours", 1)), LOG_MAX_HOURS))
        bucket = int(request.args.get("bucket", 60))
    except ValueError:
        return jsonify({"error": "invalid parameters"}), 400
    if bucket not in LOG_BUCKETS or table not in ("env", "pulse"):
        return jsonify({"error": "invalid parameters"}), 400

    channel = request.args.get("channel", "")
    cutoff = (_utcnow() - timedelta(hours=hours)).isoformat()
    bucket_expr = (
        "strftime('%Y-%m-%dT%H:%M:%S', (CAST(strftime('%s', ts) AS INTEGER) / ?) * ?, 'unixepoch')"
    )

    try:
        with get_db() as conn:
            if table == "env":
                # MAX(id) makes SQLite take the bare `water` column from the
                # newest row in the bucket (water is a label, not averageable).
                sql = ("SELECT " + bucket_expr + " AS ts, AVG(temp) AS temp, "
                       "AVG(humidity) AS humidity, AVG(co2) AS co2, water, "
                       "AVG(eggs_alive) AS eggs_alive, MAX(id) AS _last "
                       "FROM readings WHERE ts >= ? GROUP BY 1 ORDER BY 1 DESC LIMIT ?")
                args = (bucket, bucket, cutoff, LOG_MAX_ROWS + 1)
            else:
                chan_sql, chan_args = "", ()
                if channel != "":
                    chan_sql, chan_args = " AND channel = ?", (int(channel),)
                sql = ("SELECT " + bucket_expr + " AS ts, channel, AVG(bpm) AS bpm, "
                       "AVG(ir_raw) AS ir_raw, MAX(finger_on) AS finger_on "
                       "FROM pulse_readings WHERE ts >= ?" + chan_sql +
                       " GROUP BY 1, channel ORDER BY 1 DESC, channel ASC LIMIT ?")
                args = (bucket, bucket, cutoff) + chan_args + (LOG_MAX_ROWS + 1,)
            rows = [dict(r) for r in conn.execute(sql, args).fetchall()]
    except (ValueError, sqlite3.Error) as exc:
        log.error("DB log error: %s", exc)
        return jsonify({"rows": [], "truncated": False, "error": str(exc)}), 500

    truncated = len(rows) > LOG_MAX_ROWS
    rows = rows[:LOG_MAX_ROWS]
    for r in rows:
        r.pop("_last", None)
    return jsonify({"rows": rows, "truncated": truncated})


@app.route("/api/settings", methods=["GET"])
def get_settings():
    try:
        with get_db() as conn:
            rows = conn.execute("SELECT key, value FROM settings").fetchall()
        return jsonify({r["key"]: r["value"] for r in rows})
    except Exception as exc:
        log.error("DB settings read error: %s", exc)
        return jsonify({}), 500


_SETTINGS_REQUIRED_NUM = ("setpoint", "temp_min", "temp_max")
_SETTINGS_OPTIONAL_NUM = ("humidity_min", "humidity_max", "co2_max")  # blank = check disabled
_SETTINGS_ALLOWED      = {"species", *_SETTINGS_REQUIRED_NUM, *_SETTINGS_OPTIONAL_NUM}


def _clean_number(value, name, optional):
    """float(value), or None for a blank optional field. Raises ValueError otherwise."""
    if value is None or (isinstance(value, str) and value.strip() == ""):
        if optional:
            return None
        raise ValueError("%s is required" % name)
    if isinstance(value, bool):
        raise ValueError("%s must be a number" % name)
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError("%s must be a number" % name) from None
    if not math.isfinite(number):
        raise ValueError("%s must be a finite number" % name)
    return number


def _fmt_number(number):
    return "" if number is None else (str(int(number)) if number == int(number) else str(number))


@app.route("/api/settings", methods=["POST"])
def save_settings():
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or not data:
        return jsonify({"error": "invalid JSON"}), 400

    updates = {k: v for k, v in data.items() if k in _SETTINGS_ALLOWED}
    if not updates:
        return jsonify({"ok": True})

    # 1. Validate EVERYTHING before touching the DB or the live controller, so a
    #    bad request can no longer be saved and then silently dropped (which used
    #    to make the next restart fall back to Control's defaults).
    try:
        nums = {}
        for key in _SETTINGS_REQUIRED_NUM:
            if key in updates:
                nums[key] = _clean_number(updates[key], key, optional=False)
        for key in _SETTINGS_OPTIONAL_NUM:
            if key in updates:
                nums[key] = _clean_number(updates[key], key, optional=True)

        t_min = nums.get("temp_min", control.temp_min)
        t_max = nums.get("temp_max", control.temp_max)
        if t_min > t_max:
            raise ValueError("temp_min (%g) must be <= temp_max (%g)" % (t_min, t_max))
        h_min = nums["humidity_min"] if "humidity_min" in nums else control.humidity_min
        h_max = nums["humidity_max"] if "humidity_max" in nums else control.humidity_max
        if h_min is not None and h_max is not None and h_min > h_max:
            raise ValueError("humidity_min (%g) must be <= humidity_max (%g)" % (h_min, h_max))
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400

    # The setpoint the controller will really use: clamped into the (new) range.
    # Stored in that clamped form so Settings never disagrees with the live target.
    new_target = min(max(nums.get("setpoint", control.target_temperature), t_min), t_max)
    to_store = {k: v for k, v in updates.items() if k == "species"}
    for key, number in nums.items():
        to_store[key] = _fmt_number(number)
    if "setpoint" in nums or new_target != control.target_temperature:
        to_store["setpoint"] = _fmt_number(new_target)

    # 2. Persist.
    try:
        with get_db() as conn:
            for key, value in to_store.items():
                conn.execute(
                    "INSERT INTO settings (key, value) VALUES (?, ?) "
                    "ON CONFLICT(key) DO UPDATE SET value=excluded.value",
                    (key, str(value)),
                )
    except Exception as exc:
        log.error("DB settings write error: %s", exc)
        return jsonify({"error": str(exc)}), 500

    # 3. Apply to the live Control loop immediately.
    try:
        control.set_temperature_limits(t_min, t_max)
        if "humidity_min" in nums or "humidity_max" in nums:
            control.set_humidity_limits(h_min, h_max)
        if "co2_max" in nums:
            control.set_co2_limits(nums["co2_max"])
        control.change_temp(new_target)
    except ValueError as exc:   # shouldn't happen after validation
        log.exception("Failed to apply updated settings to Control")
        return jsonify({"error": str(exc)}), 500

    return jsonify({"ok": True, "setpoint": new_target})


@app.route("/api/shutdown", methods=["POST"])
def api_shutdown():
    """
    Power off the Raspberry Pi from the dashboard.

    We only *request* the OS shutdown here. systemd then sends SIGTERM to this
    process, and _handle_exit_signal() turns that into a normal exit, so
    control.cleanup() still runs (Peltier off, exhaust fan off, water valve
    closed, vent servo closed). If the shutdown command itself fails we return
    an error and leave the incubator running normally.

    Needs passwordless sudo for `shutdown` (default for the `pi` user on
    Raspberry Pi OS). The JSON body must contain {"confirm": "shutdown"} so a
    stray request can't power the unit off.
    """
    body = request.get_json(silent=True) or {}
    if body.get("confirm") != "shutdown":
        return jsonify({"error": "confirmation missing"}), 400

    log.warning("Shutdown requested from the dashboard (%s)", request.remote_addr)
    last_err = "no shutdown command found"
    for cmd in (["sudo", "-n", "shutdown", "-h", "now"],
                ["sudo", "-n", "systemctl", "poweroff"]):
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.SubprocessError) as exc:
            last_err = str(exc)
            continue
        if result.returncode == 0:
            return jsonify({"ok": True})
        last_err = (result.stderr or result.stdout or f"exit code {result.returncode}").strip()

    log.error("Shutdown command failed: %s", last_err)
    return jsonify({"error": last_err}), 500


if __name__ == "__main__":
    log.info("Starting Incubator Monitor on http://0.0.0.0:5000")
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)