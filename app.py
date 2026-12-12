# Flask web server: serves the dashboard and API, sets up the database, and runs
# background threads for sensor polling, control and logging.

import atexit
import collections
import hmac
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
import database
from sensor import Sensor
from control import Control

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s  %(levelname)-8s  %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S",
)
logging.getLogger("werkzeug").setLevel(logging.WARNING)
log = logging.getLogger(__name__)
try:
    database.setup_stdlib_db_logging()
except Exception:
    log.exception("Could not set up logging to the database -- continuing with console logging only")

def _utcnow():
    return datetime.now(timezone.utc).replace(tzinfo=None)

BASE_DIR       = os.path.dirname(os.path.abspath(__file__))
DB_PATH        = os.environ.get("INCUBATOR_DB", os.path.join(BASE_DIR, "incubator.db"))
RETENTION_DAYS = 31
PULSE_RETENTION_DAYS = 14
READING_SETTING_COLS = ("setpoint", "temp_min", "temp_max", "humidity_min", "humidity_max", "co2_max")


@contextmanager
def get_db():
    conn = sqlite3.connect(DB_PATH, timeout=10)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA journal_mode=WAL")
    conn.execute("PRAGMA synchronous=NORMAL")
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
                eggs_alive INTEGER,  -- eggs with a recent heartbeat (NULL = no heartbeat sensors)
                peltier   TEXT,      -- 'heating' / 'cooling' / 'idle' at the time of the reading
                vent      TEXT,      -- 'open' / 'closed' at the time of the reading
                valve     TEXT,      -- 'open' if the water valve opened at any time since the previous row, else 'closed'
                -- settings in effect when this reading was taken (NULL = not recorded / check disabled)
                setpoint     REAL,
                temp_min     REAL,
                temp_max     REAL,
                humidity_min REAL,
                humidity_max REAL,
                co2_max      REAL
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

            -- when each egg was put in (epoch seconds), for the "days in incubator" counter
            CREATE TABLE IF NOT EXISTS egg_added (
                channel   INTEGER PRIMARY KEY,   -- egg_id (0-7)
                added_at  INTEGER NOT NULL
            );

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
        cols = {row[1] for row in conn.execute("PRAGMA table_info(readings)")}
        if "eggs_alive" not in cols:
            conn.execute("ALTER TABLE readings ADD COLUMN eggs_alive INTEGER")
        for col in ("peltier", "vent", "valve"):
            if col not in cols:
                conn.execute("ALTER TABLE readings ADD COLUMN %s TEXT" % col)
        for col in READING_SETTING_COLS:
            if col not in cols:
                conn.execute("ALTER TABLE readings ADD COLUMN %s REAL" % col)
    log.info("Database ready at %s", DB_PATH)


def write_reading(state: dict):
    try:
        limits = control.get_settings_snapshot()
    except Exception:
        log.exception("Could not read current settings for the log row")
        limits = {}
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO readings (ts, temp, humidity, co2, water, eggs_alive, peltier, vent, valve, "
                + ", ".join(READING_SETTING_COLS) + ") "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, " + ", ".join("?" * len(READING_SETTING_COLS)) + ")",
                (
                    _utcnow().isoformat(timespec="seconds"),
                    state.get("temp"),
                    state.get("humidity"),
                    state.get("co2"),
                    state.get("water"),
                    state.get("eggs_alive"),
                    state.get("peltier"),
                    state.get("vent"),
                    state.get("valve"),
                )
                + tuple(limits.get(c) for c in READING_SETTING_COLS),
            )
    except Exception as exc:
        log.error("DB write error: %s", exc)

def purge_old_readings():
    cutoff = (_utcnow() - timedelta(days=RETENTION_DAYS)).isoformat()
    pulse_cutoff = (_utcnow() - timedelta(days=PULSE_RETENTION_DAYS)).isoformat()
    try:
        with get_db() as conn:
            r1 = conn.execute("DELETE FROM readings WHERE ts < ?", (cutoff,))
            r2 = conn.execute("DELETE FROM pulse_readings WHERE ts < ?", (pulse_cutoff,))
            if r1.rowcount or r2.rowcount:
                log.info("Purged %d env + %d pulse readings", r1.rowcount, r2.rowcount)
    except Exception as exc:
        log.error("DB purge error: %s", exc)
    try:
        removed = database.purge_old_logs(RETENTION_DAYS)
        if removed:
            log.info("Purged %d old log rows", removed)
    except Exception as exc:
        log.error("DB log purge error: %s", exc)

_state = {
    "temp":     None,
    "humidity": None,
    "co2":      None,
    "water":    None,
    "temp_stalled": False,
}
_state_lock = threading.Lock()
_state_updated = float("-inf")
_eggs_alive_latest = None

TEMP_STALL_WINDOW_S     = 10 * 60
TEMP_STALL_TOLERANCE_C  = 0.15
SETPOINT_REACHED_TOL_C  = 0.5
_temp_history = collections.deque()

sensor = Sensor()
control = Control(sensor=sensor)
atexit.register(sensor.cleanup)

ENV_POLL_INTERVAL       = 5
DB_WRITE_INTERVAL       = 30
LOOP_TICK               = 1
PURGE_INTERVAL          = 86400
PULSE_DB_WRITE_INTERVAL = 15
EGG_ALIVE_HOLD_S        = 60
_WATER_STATUS_BY_LEVEL = {0: "LOW", 1: "OK", 2: "FULL"}

def _co2_retry_read(getter, attempts, delay_s):
    value = None
    for i in range(attempts):
        value = getter()
        if value is not None:
            return value
        if i < attempts - 1:
            time.sleep(delay_s)
    return value

SENSOR_CALL_TIMEOUT_S = 15
_inflight = {}
_inflight_warned = {}

# Runs a sensor call in its own thread with a timeout, so one hung sensor cannot
# stall the polling loop.
def _guarded(name, fn):
    prev = _inflight.get(name)
    if prev is not None and prev.is_alive():
        if time.monotonic() - _inflight_warned.get(name, float("-inf")) >= 60:
            _inflight_warned[name] = time.monotonic()
            log.error("%s read is still stuck from an earlier poll -- skipping it", name)
        return None

    box = {}

    def _run():
        try:
            box["value"] = fn()
        except Exception:
            log.exception("%s read failed", name)

    worker = threading.Thread(target=_run, name="read-" + name, daemon=True)
    _inflight[name] = worker
    worker.start()
    worker.join(SENSOR_CALL_TIMEOUT_S)
    if worker.is_alive():
        log.error("%s read timed out after %ds -- continuing without it", name, SENSOR_CALL_TIMEOUT_S)
        return None
    return box.get("value")

def _temp_stalled(temp):
    now = time.monotonic()
    if temp is None:
        _temp_history.clear()
        return False
    _temp_history.append((now, temp))
    while _temp_history and now - _temp_history[0][0] > TEMP_STALL_WINDOW_S + 2 * ENV_POLL_INTERVAL:
        _temp_history.popleft()
    if now - _temp_history[0][0] < TEMP_STALL_WINDOW_S:
        return False
    values = [t for _, t in _temp_history]
    if max(values) - min(values) > TEMP_STALL_TOLERANCE_C:
        return False
    try:
        setpoint = control.get_settings_snapshot().get("setpoint")
    except Exception:
        return False
    return setpoint is not None and abs(temp - setpoint) > SETPOINT_REACHED_TOL_C


def _read_sensors():
    new = {
        "temp":     _guarded("temperature", sensor.get_temperature),
        "humidity": _guarded("humidity", sensor.get_humidity),
        "co2":      _guarded("co2", sensor.get_co2),
    }
    water_level = _guarded("water", sensor.get_water)
    new["water"] = _WATER_STATUS_BY_LEVEL.get(water_level) if water_level is not None else None
    new["temp_stalled"] = _temp_stalled(new["temp"])
    global _state_updated
    with _state_lock:
        _state.update(new)
        _state_updated = time.monotonic()
        snapshot = dict(_state)
    return snapshot

def _write_pulse_readings():
    ts = _utcnow().isoformat(timespec="seconds")
    rows = []
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        status = sensor.get_heartbeat_status(egg_id)
        if status is None:
            continue
        rows.append((ts, egg_id, status["bpm"], status["ir"], 1 if status["present"] else 0))
    if not rows:
        return
    try:
        with get_db() as conn:
            conn.executemany(
                "INSERT INTO pulse_readings (ts, channel, bpm, ir_raw, finger_on) "
                "VALUES (?, ?, ?, ?, ?)",
                rows,
            )
    except Exception as exc:
        log.error("DB pulse write error: %s", exc)

_last_heartbeat_seen = {}

def _count_eggs_alive():
    now = time.monotonic()
    mounted = 0
    alive = 0
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        mounted += 1
        status = sensor.get_heartbeat_status(egg_id)
        if status and status["present"] and status["bpm"]:
            _last_heartbeat_seen[egg_id] = now
        if now - _last_heartbeat_seen.get(egg_id, float("-inf")) <= EGG_ALIVE_HOLD_S:
            alive += 1
    return alive if mounted else None


EGG_REMOVED_AFTER_S = 60 * 60
_egg_added = {}
_egg_absent_since = {}
_egg_added_lock = threading.Lock()


def _load_egg_added():
    try:
        with get_db() as conn:
            rows = conn.execute("SELECT channel, added_at FROM egg_added").fetchall()
        with _egg_added_lock:
            _egg_added.clear()
            _egg_added.update({r["channel"]: r["added_at"] for r in rows})
    except Exception:
        log.exception("Could not load the egg start dates")


def _set_egg_added(channel, added_at):
    with get_db() as conn:
        if added_at is None:
            conn.execute("DELETE FROM egg_added WHERE channel = ?", (channel,))
        else:
            conn.execute(
                "INSERT INTO egg_added (channel, added_at) VALUES (?, ?) "
                "ON CONFLICT(channel) DO UPDATE SET added_at = excluded.added_at",
                (channel, int(added_at)),
            )
    with _egg_added_lock:
        if added_at is None:
            _egg_added.pop(channel, None)
        else:
            _egg_added[channel] = int(added_at)


def _days_in(channel):
    with _egg_added_lock:
        added = _egg_added.get(channel)
    if added is None:
        return None
    return max(0, int((time.time() - added) // 86400))


# Starts an egg's day counter when it is detected, and clears it only after the
# egg has been absent for a while.
def _track_egg_added():
    now = time.time()
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        status = sensor.get_heartbeat_status(egg_id)
        if not status:
            continue
        if status["present"]:
            _egg_absent_since.pop(egg_id, None)
            with _egg_added_lock:
                known = egg_id in _egg_added
            if not known:
                _set_egg_added(egg_id, now)
                log.info("Egg %d detected -- day counter started", egg_id)
        else:
            since = _egg_absent_since.setdefault(egg_id, now)
            with _egg_added_lock:
                known = egg_id in _egg_added
            if known and now - since >= EGG_REMOVED_AFTER_S:
                _set_egg_added(egg_id, None)
                _egg_absent_since.pop(egg_id, None)
                log.info("Egg %d not detected for %d min -- day counter cleared", egg_id, EGG_REMOVED_AFTER_S // 60)


def _next_deadline(deadline, interval, now):
    deadline += interval
    return deadline if deadline > now else now + interval


def _sleep_until(*deadlines):
    time.sleep(max(0.01, min(LOOP_TICK, min(deadlines) - time.monotonic())))


def _aligned_start(interval, min_delay=0.0):
    delay = (interval / 2.0 - time.time()) % interval
    if delay < min_delay:
        delay += interval
    return time.monotonic() + delay


CLOCK_JUMP_S = 2.0


class _ClockWatch:

    def __init__(self):
        self._offset = time.time() - time.monotonic()

    def jumped(self):
        offset = time.time() - time.monotonic()
        if abs(offset - self._offset) > CLOCK_JUMP_S:
            self._offset = offset
            return True
        return False


def _env_loop():
    global _eggs_alive_latest
    next_run = time.monotonic()
    while True:
        now = time.monotonic()
        if now >= next_run:
            next_run = _next_deadline(next_run, ENV_POLL_INTERVAL, now)
            try:
                _read_sensors()
                try:
                    _eggs_alive_latest = _count_eggs_alive()
                except Exception:
                    log.exception("Counting live eggs failed")
                    _eggs_alive_latest = None
                try:
                    _track_egg_added()
                except Exception:
                    log.exception("Updating the egg day counters failed")
            except Exception:
                log.exception("Environment poll failed -- will retry in %ds", ENV_POLL_INTERVAL)
        _sleep_until(next_run)


# Saves a row at fixed intervals. Stale sensor data is logged as empty instead
# of repeating old values.
def _db_loop():
    next_write = _aligned_start(DB_WRITE_INTERVAL, min_delay=10)
    clock = _ClockWatch()
    while True:
        now = time.monotonic()
        if clock.jumped():
            log.info("System clock stepped -- re-aligning the log rows")
            next_write = _aligned_start(DB_WRITE_INTERVAL)
        if now >= next_write:
            next_write = _next_deadline(next_write, DB_WRITE_INTERVAL, now)
            try:
                with _state_lock:
                    snapshot = dict(_state)
                    age = now - _state_updated
                if age > 3 * DB_WRITE_INTERVAL:
                    log.warning("Sensor data is %.0f s old -- logging empty readings", age)
                    snapshot = {k: None for k in snapshot}
                    snapshot["eggs_alive"] = None
                else:
                    snapshot["eggs_alive"] = _eggs_alive_latest
                try:
                    snapshot.update(control.get_status_snapshot(valve_window_s=DB_WRITE_INTERVAL))
                except Exception:
                    log.exception("Could not read peltier/vent status for the log row")
                write_reading(snapshot)
            except Exception:
                log.exception("Database logging failed -- will retry in %ds", DB_WRITE_INTERVAL)
        _sleep_until(next_write)


def _pulse_loop():
    next_pulse = _aligned_start(PULSE_DB_WRITE_INTERVAL)
    next_purge = time.monotonic()
    clock = _ClockWatch()
    while True:
        now = time.monotonic()
        if clock.jumped():
            log.info("System clock stepped -- re-aligning the pulse rows")
            next_pulse = _aligned_start(PULSE_DB_WRITE_INTERVAL)
        if now >= next_pulse:
            next_pulse = _next_deadline(next_pulse, PULSE_DB_WRITE_INTERVAL, now)
            try:
                _write_pulse_readings()
            except Exception:
                log.exception("Pulse logging failed -- will retry")
        if now >= next_purge:
            next_purge = _next_deadline(next_purge, PURGE_INTERVAL, now)
            try:
                purge_old_readings()
            except Exception:
                log.exception("Purge failed -- will retry")
        _sleep_until(next_pulse, next_purge)


init_db()
_load_egg_added()

def _load_persisted_settings():
    try:
        with get_db() as conn:
            rows = conn.execute("SELECT key, value FROM settings").fetchall()
        return {r["key"]: r["value"] for r in rows}
    except Exception:
        log.exception("Failed to read persisted settings")
        return {}

def _parse_optional_float(value):
    if value is None:
        return None
    if isinstance(value, str) and value.strip() == "":
        return None
    return float(value)

_settings = _load_persisted_settings()
try:
    control.set_temperature_limits(
        float(_settings.get("temp_min", control.temp_min)),
        float(_settings.get("temp_max", control.temp_max)),
    )
except (TypeError, ValueError):
    log.exception("Saved temp_min/temp_max are invalid -- keeping Control's default range")

try:
    control.change_temp(float(_settings.get("setpoint", control.target_temperature)))
except (TypeError, ValueError):
    log.exception("Saved setpoint is invalid -- keeping Control's default target")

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
atexit.register(control.cleanup)

def _handle_exit_signal(signum, frame):
    log.info("Received signal %s -- shutting down", signum)
    raise SystemExit(0)

for _sig in (signal.SIGTERM, signal.SIGHUP):
    try:
        signal.signal(_sig, _handle_exit_signal)
    except ValueError:  
        pass

_env_thread = threading.Thread(target=_env_loop, name="env-loop", daemon=True)
_env_thread.start()
_pulse_thread = threading.Thread(target=_pulse_loop, name="pulse-loop", daemon=True)
_pulse_thread.start()
_db_thread = threading.Thread(target=_db_loop, name="db-loop", daemon=True)
_db_thread.start()
log.info("Sensor polling threads started")

app = Flask(__name__, static_folder=None)

API_TOKEN = os.environ.get("INCUBATOR_TOKEN", "")
HOST      = os.environ.get("INCUBATOR_HOST", "0.0.0.0")
if not API_TOKEN:
    log.warning("INCUBATOR_TOKEN is not set: anyone who can reach port 5000 can change settings or shut the Pi down")


@app.before_request
def _require_token_for_writes():
    if not API_TOKEN or request.method in ("GET", "HEAD", "OPTIONS"):
        return None
    supplied = request.headers.get("X-Incubator-Token", "")
    if not hmac.compare_digest(supplied.encode("utf-8"), API_TOKEN.encode("utf-8")):
        return jsonify({"error": "unauthorized"}), 401
    return None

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
    try:
        snapshot["ages"] = sensor.get_ages()
    except Exception:
        log.exception("Could not read sensor ages for /api/data")
    try:
        snapshot.update(control.get_status_snapshot())
    except Exception:
        log.exception("Could not read peltier/vent status for /api/data")
    return jsonify(snapshot)

@app.route("/api/pulse")
def api_pulse():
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
            "days_in":    _days_in(egg_id),
        })
    return jsonify({"sensors": sensors})


@app.route("/api/eggs/<int:channel>/added", methods=["POST"])
def api_egg_added(channel):
    if not 0 <= channel < Sensor.NUM_EGGS:
        return jsonify({"error": "invalid egg"}), 400
    data = request.get_json(silent=True) or {}
    if data.get("clear"):
        _set_egg_added(channel, None)
    else:
        try:
            days = int(data.get("days_ago"))
        except (TypeError, ValueError):
            return jsonify({"error": "days_ago must be a whole number"}), 400
        if not 0 <= days <= 400:
            return jsonify({"error": "days_ago must be between 0 and 400"}), 400
        _set_egg_added(channel, time.time() - days * 86400)
    return jsonify({"channel": channel, "days_in": _days_in(channel)})


@app.route("/api/heartbeat/reset", methods=["POST"])
def api_heartbeat_reset():
    sensor.reset_heartbeat_calibration()
    return jsonify(sensor.calibration_status)


@app.route("/api/heartbeat/calibrate", methods=["GET", "POST"])
def api_heartbeat_calibrate():
    if request.method == "POST":
        body = request.get_json(silent=True)
        if not isinstance(body, dict) or "live" not in body or "dead" not in body:
            return jsonify({"error": 'body must be {"live": [egg ids], "dead": [egg ids]}'}), 400
        live, dead = body["live"], body["dead"]
        if not isinstance(live, list) or not isinstance(dead, list):
            return jsonify({"error": "live and dead must be lists of egg ids"}), 400
        started, reason = sensor.start_heartbeat_calibration(live, dead)
        if not started:
            return jsonify({"error": reason}), 409 if reason == "calibration already running" else 400
        return jsonify({"started": True, "live": live, "dead": dead})
    return jsonify(sensor.calibration_status)


@app.route("/api/co2/calibrate", methods=["GET", "POST"])
def api_co2_calibrate():
    if request.method == "POST":
        body = request.get_json(silent=True)
        if not isinstance(body, dict) or "ppm" not in body:
            return jsonify({"error": 'body must be {"ppm": <reference CO2 in ppm>}'}), 400
        try:
            ok, message = sensor.calibrate_co2(body["ppm"])
        except ValueError as exc:
            return jsonify({"error": str(exc)}), 400
        status = sensor.co2_calibration_status()
        if not ok:
            return jsonify({"error": message, "status": status}), 409
        return jsonify({"calibrated": True, "message": message, "status": status})
    return jsonify(sensor.co2_calibration_status())


@app.route("/api/water/debug")
def api_water_debug():
    return jsonify(sensor.get_water_debug())


HISTORY_DEFAULT_HOURS  = 24
HISTORY_MAX_HOURS      = 24
HISTORY_BUCKET_SECONDS = 300


@app.route("/api/history")
def api_history():
    try:
        hours = min(int(request.args.get("hours", HISTORY_DEFAULT_HOURS)), HISTORY_MAX_HOURS)
    except ValueError:
        hours = HISTORY_DEFAULT_HOURS
    cutoff = (_utcnow() - timedelta(hours=hours)).isoformat()
    try:
        with get_db() as conn:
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


LOG_MAX_HOURS = 24 * RETENTION_DAYS
LOG_MAX_ROWS  = 20000
LOG_BUCKETS   = {30, 60, 300, 3600}


# Returns log data averaged into time buckets over the requested range.
@app.route("/api/log")
def api_log():
    table = request.args.get("table", "env")
    max_hours = LOG_MAX_HOURS if table == "env" else 24 * PULSE_RETENTION_DAYS
    try:
        hours = max(1, min(int(request.args.get("hours", 1)), max_hours))
        bucket = int(request.args.get("bucket", 60))
    except ValueError:
        return jsonify({"error": "invalid parameters"}), 400
    if bucket not in LOG_BUCKETS or table not in ("env", "pulse"):
        return jsonify({"error": "invalid parameters"}), 400

    channel = request.args.get("channel", "")
    if channel != "":
        try:
            channel = int(channel)
        except ValueError:
            return jsonify({"error": "invalid parameters"}), 400
    cutoff = (_utcnow() - timedelta(hours=hours)).isoformat()
    bucket_expr = (
        "strftime('%Y-%m-%dT%H:%M:%S', (CAST(strftime('%s', ts) AS INTEGER) / ?) * ?, 'unixepoch')"
    )

    try:
        with get_db() as conn:
            if table == "env":
                sql = ("SELECT " + bucket_expr + " AS ts, AVG(temp) AS temp, "
                       "AVG(humidity) AS humidity, AVG(co2) AS co2, water, peltier, vent, "
                       "CASE WHEN COUNT(valve) = 0 THEN NULL WHEN SUM(valve = 'open') > 0 THEN 'open' ELSE 'closed' END AS valve, "
                       "AVG(eggs_alive) AS eggs_alive, "
                       "setpoint, temp_min, temp_max, humidity_min, humidity_max, co2_max, "
                       "MAX(id) AS _last "
                       "FROM readings WHERE ts >= ? GROUP BY 1 ORDER BY 1 DESC LIMIT ?")
                args = (bucket, bucket, cutoff, LOG_MAX_ROWS + 1)
            else:
                chan_sql, chan_args = "", ()
                if channel != "":
                    chan_sql, chan_args = " AND channel = ?", (channel,)
                sql = ("SELECT " + bucket_expr + " AS ts, channel, AVG(bpm) AS bpm, "
                       "AVG(ir_raw) AS ir_raw, MAX(finger_on) AS finger_on "
                       "FROM pulse_readings WHERE ts >= ?" + chan_sql +
                       " GROUP BY 1, channel ORDER BY 1 DESC, channel ASC LIMIT ?")
                args = (bucket, bucket, cutoff) + chan_args + (LOG_MAX_ROWS + 1,)
            rows = [dict(r) for r in conn.execute(sql, args).fetchall()]
    except sqlite3.Error as exc:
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
_SETTINGS_OPTIONAL_NUM = ("humidity_min", "humidity_max", "co2_max")
_SETTINGS_ALLOWED      = {"species", *_SETTINGS_REQUIRED_NUM, *_SETTINGS_OPTIONAL_NUM}


def _clean_number(value, name, optional):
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

    new_target = min(max(nums.get("setpoint", control.target_temperature), t_min), t_max)
    to_store = {k: v for k, v in updates.items() if k == "species"}
    for key, number in nums.items():
        to_store[key] = _fmt_number(number)
    if "setpoint" in nums or new_target != control.target_temperature:
        to_store["setpoint"] = _fmt_number(new_target)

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

    try:
        control.set_temperature_limits(t_min, t_max)
        if "humidity_min" in nums or "humidity_max" in nums:
            control.set_humidity_limits(h_min, h_max)
        if "co2_max" in nums:
            control.set_co2_limits(nums["co2_max"])
        control.change_temp(new_target)
    except ValueError as exc:
        log.exception("Failed to apply updated settings to Control")
        return jsonify({"error": str(exc)}), 500

    return jsonify({"ok": True, "setpoint": new_target})

@app.route("/api/shutdown", methods=["POST"])
def api_shutdown():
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
    log.info("Starting Incubator Monitor on http://%s:5000", HOST)
    app.run(host=HOST, port=5000, debug=False, threaded=True)