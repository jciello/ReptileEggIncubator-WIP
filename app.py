<<<<<<< HEAD
"""
Reptile Incubator Monitor — Flask backend
Delegates all hardware access (DS18B20, DHT22, SCD40, 14x MAX30105 heartbeat
sensors) to the Sensor class in sensor.py. Serves live data and history via
REST API. Uses SQLite for persistence.
"""

import logging
import sqlite3
import threading
import time
from contextlib import contextmanager
from datetime import datetime, timedelta

from flask import Flask, jsonify, request, send_from_directory

from sensor import Sensor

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
                channel    INTEGER NOT NULL,  -- egg_id (0-13)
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


def write_pulse_reading(egg_id: int, bpm, ir_raw: int, present: bool):
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO pulse_readings (ts, channel, bpm, ir_raw, finger_on) "
                "VALUES (?, ?, ?, ?, ?)",
                (
                    datetime.utcnow().isoformat(timespec="seconds"),
                    egg_id,
                    bpm,
                    ir_raw,
                    1 if present else 0,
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
# Shared state
# ---------------------------------------------------------------------------
_state = {
    "temp":     None,
    "humidity": None,
    "co2":      None,
    "water":    "LOW",
}
_state_lock = threading.Lock()

# ---------------------------------------------------------------------------
# Hardware
# ---------------------------------------------------------------------------
sensor = Sensor()

# ---------------------------------------------------------------------------
# Background thread — env + pulse polling
# ---------------------------------------------------------------------------
POLL_INTERVAL            = 5
PURGE_INTERVAL           = 86400
PULSE_DB_WRITE_INTERVAL  = 5   # write pulse readings to DB every 5 s


def _read_sensors():
    """Pulls a fresh snapshot from the DS18B20 / DHT22 / SCD40 via Sensor."""
    new = {
        "temp":     sensor.get_temperature(),
        "humidity": sensor.get_humidity(),
        "co2":      sensor.get_co2(),
        # NOTE: Sensor._read_water_level() is a placeholder (raises
        # NotImplementedError and is never called), so get_water() currently
        # just returns the cached default of 0.0 -> always reports "LOW"
        # until a real water probe is wired up in sensor.py.
        "water":    "OK" if sensor.get_water() else "LOW",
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


def _background_loop():
    last_purge = 0.0
    last_pulse_write = 0.0
    while True:
        snapshot = _read_sensors()
        write_reading(snapshot)

        now = time.time()
        if now - last_pulse_write >= PULSE_DB_WRITE_INTERVAL:
            last_pulse_write = now
            _write_pulse_readings()

        if now - last_purge >= PURGE_INTERVAL:
            purge_old_readings()
            last_purge = now

        time.sleep(POLL_INTERVAL)


# ---------------------------------------------------------------------------
# Startup
# ---------------------------------------------------------------------------
init_db()

_env_thread = threading.Thread(target=_background_loop, daemon=True)
_env_thread.start()
log.info("Sensor polling thread started")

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
    Live heartbeat sensor state — only for eggs with a currently-mounted
    MAX30105 sensor (i.e. it initialized successfully at startup).
    Returns: { "sensors": [ { "egg_id": 0, "present": bool, "bpm": float|null,
                               "ir": int, "quality_ok": bool }, ... ] }
    """
    sensors = []
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        status = sensor.get_heartbeat_status(egg_id)
        if status is None:
            continue
        sensors.append({
            "egg_id":     egg_id,
            "present":    status["present"],
            "bpm":        status["bpm"],
            "ir":         status["ir"],
            "quality_ok": status["quality_ok"],
        })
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
=======
"""
Reptile Incubator Monitor — Flask backend
Delegates all hardware access (DS18B20, DHT22, SCD40, 14x MAX30105 heartbeat
sensors) to the Sensor class in sensor.py. Serves live data and history via
REST API. Uses SQLite for persistence.
"""

import logging
import sqlite3
import threading
import time
from contextlib import contextmanager
from datetime import datetime, timedelta

from flask import Flask, jsonify, request, send_from_directory

from sensor import Sensor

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
                channel    INTEGER NOT NULL,  -- egg_id (0-13)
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


def write_pulse_reading(egg_id: int, bpm, ir_raw: int, present: bool):
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO pulse_readings (ts, channel, bpm, ir_raw, finger_on) "
                "VALUES (?, ?, ?, ?, ?)",
                (
                    datetime.utcnow().isoformat(timespec="seconds"),
                    egg_id,
                    bpm,
                    ir_raw,
                    1 if present else 0,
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
# Shared state
# ---------------------------------------------------------------------------
_state = {
    "temp":     None,
    "humidity": None,
    "co2":      None,
    "water":    "LOW",
}
_state_lock = threading.Lock()

# ---------------------------------------------------------------------------
# Hardware
# ---------------------------------------------------------------------------
sensor = Sensor()

# ---------------------------------------------------------------------------
# Background thread — env + pulse polling
# ---------------------------------------------------------------------------
POLL_INTERVAL            = 5
PURGE_INTERVAL           = 86400
PULSE_DB_WRITE_INTERVAL  = 5   # write pulse readings to DB every 5 s


def _read_sensors():
    """Pulls a fresh snapshot from the DS18B20 / DHT22 / SCD40 via Sensor."""
    new = {
        "temp":     sensor.get_temperature(),
        "humidity": sensor.get_humidity(),
        "co2":      sensor.get_co2(),
        # NOTE: Sensor._read_water_level() is a placeholder (raises
        # NotImplementedError and is never called), so get_water() currently
        # just returns the cached default of 0.0 -> always reports "LOW"
        # until a real water probe is wired up in sensor.py.
        "water":    "OK" if sensor.get_water() else "LOW",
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


def _background_loop():
    last_purge = 0.0
    last_pulse_write = 0.0
    while True:
        snapshot = _read_sensors()
        write_reading(snapshot)

        now = time.time()
        if now - last_pulse_write >= PULSE_DB_WRITE_INTERVAL:
            last_pulse_write = now
            _write_pulse_readings()

        if now - last_purge >= PURGE_INTERVAL:
            purge_old_readings()
            last_purge = now

        time.sleep(POLL_INTERVAL)


# ---------------------------------------------------------------------------
# Startup
# ---------------------------------------------------------------------------
init_db()

_env_thread = threading.Thread(target=_background_loop, daemon=True)
_env_thread.start()
log.info("Sensor polling thread started")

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
    Live heartbeat sensor state — only for eggs with a currently-mounted
    MAX30105 sensor (i.e. it initialized successfully at startup).
    Returns: { "sensors": [ { "egg_id": 0, "present": bool, "bpm": float|null,
                               "ir": int, "quality_ok": bool }, ... ] }
    """
    sensors = []
    for egg_id in range(Sensor.NUM_EGGS):
        if sensor.heartbeat_sensors[egg_id] is None:
            continue
        status = sensor.get_heartbeat_status(egg_id)
        if status is None:
            continue
        sensors.append({
            "egg_id":     egg_id,
            "present":    status["present"],
            "bpm":        status["bpm"],
            "ir":         status["ir"],
            "quality_ok": status["quality_ok"],
        })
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
>>>>>>> caa1f9722128bd405e44c57226d3bfb12802f18a
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)