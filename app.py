"""
Reptile Incubator Monitor — Flask backend
Reads DHT22, MH-Z19B, and a float switch; serves live data and history
via a REST API. Uses SQLite for sensor history and settings persistence.
"""

import logging
import sqlite3
import time
import threading
from datetime import datetime, timedelta
from contextlib import contextmanager

from flask import Flask, jsonify, request, send_from_directory

# ---------------------------------------------------------------------------
# Hardware imports — gracefully stubbed when sensors are not connected.
# SENSOR_MODE is set automatically; False = return simulated values.
# ---------------------------------------------------------------------------
try:
    import board
    import adafruit_dht
    import RPi.GPIO as GPIO
    import mh_z19
    SENSOR_MODE = True
except ImportError:
    SENSOR_MODE = False
    board = adafruit_dht = GPIO = mh_z19 = None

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
DB_PATH = "/home/turtlemaster/ReptileEggIncubator-WIP/incubator.db"
RETENTION_DAYS = 31


@contextmanager
def get_db():
    """Thread-safe SQLite connection context manager."""
    conn = sqlite3.connect(DB_PATH, timeout=10)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA journal_mode=WAL")   # allows concurrent reads
    try:
        yield conn
        conn.commit()
    except Exception:
        conn.rollback()
        raise
    finally:
        conn.close()


def init_db():
    """Create tables if they don't exist."""
    with get_db() as conn:
        conn.executescript("""
            CREATE TABLE IF NOT EXISTS readings (
                id        INTEGER PRIMARY KEY AUTOINCREMENT,
                ts        TEXT    NOT NULL,          -- ISO-8601 UTC
                temp      REAL,
                humidity  REAL,
                co2       INTEGER,
                water     TEXT
            );
            CREATE INDEX IF NOT EXISTS idx_readings_ts ON readings (ts);

            CREATE TABLE IF NOT EXISTS settings (
                key   TEXT PRIMARY KEY,
                value TEXT NOT NULL
            );

            -- Default settings (ignored if rows already exist)
            INSERT OR IGNORE INTO settings (key, value) VALUES
                ('setpoint',    '28'),
                ('temp_min',    '24'),
                ('temp_max',    '32'),incub
                ('humidity_min','60'),
                ('humidity_max','80'),
                ('co2_max',     '2000');
        """)
    log.info("Database ready at %s", DB_PATH)


def write_reading(state: dict):
    """Persist one sensor snapshot to the readings table."""
    try:
        with get_db() as conn:
            conn.execute(
                "INSERT INTO readings (ts, temp, humidity, co2, water) "
                "VALUES (?, ?, ?, ?, ?)",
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


def purge_old_readings():
    """Delete readings older than RETENTION_DAYS."""
    cutoff = (datetime.utcnow() - timedelta(days=RETENTION_DAYS)).isoformat()
    try:
        with get_db() as conn:
            cur = conn.execute(
                "DELETE FROM readings WHERE ts < ?", (cutoff,)
            )
            if cur.rowcount:
                log.info("Purged %d old readings (> %d days)", cur.rowcount, RETENTION_DAYS)
    except Exception as exc:
        log.error("DB purge error: %s", exc)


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
    log.warning("Sensor mode: STUB — hardware libraries not found; returning simulated values")

# ---------------------------------------------------------------------------
# Shared state — last known good values
# ---------------------------------------------------------------------------
_state = {
    "temp":     28.0,
    "humidity": 65.0,
    "co2":      450,
    "water":    "OK",
}
_state_lock = threading.Lock()

# ---------------------------------------------------------------------------
# Background thread — sensor polling + daily purge
# ---------------------------------------------------------------------------
POLL_INTERVAL  = 5      # seconds between sensor reads
PURGE_INTERVAL = 86400  # seconds between DB purge runs (24 h)


def _read_sensors():
    """Read all sensors; update _state with successfully-read values."""
    new = {}

    if not SENSOR_MODE:
        # Stub mode — simulate gentle fluctuation around defaults
        import random
        with _state_lock:
            new["temp"]     = round(_state["temp"]     + random.uniform(-0.2, 0.2), 1)
            new["humidity"] = round(_state["humidity"] + random.uniform(-0.5, 0.5), 1)
            new["co2"]      = max(400, _state["co2"]   + random.randint(-10, 10))
            new["water"]    = "OK"
    else:
        # DHT22 — temperature + humidity
        try:
            temp = dht_sensor.temperature
            hum  = dht_sensor.humidity
            if temp is not None and hum is not None:
                new["temp"]     = round(float(temp), 1)
                new["humidity"] = round(float(hum),  1)
            else:
                log.warning("DHT22 returned None — keeping last known value")
        except RuntimeError as exc:
            log.error("DHT22 read error: %s", exc)
        except Exception as exc:
            log.error("DHT22 unexpected error: %s", exc)

        # MH-Z19B — CO2 PPM
        try:
            result = mh_z19.read_all()
            if result and "co2" in result:
                new["co2"] = int(result["co2"])
            else:
                log.warning("MH-Z19B returned no data — keeping last known value")
        except Exception as exc:
            log.error("MH-Z19B read error: %s", exc)

        # Float switch — water level
        try:
            new["water"] = "OK" if GPIO.input(FLOAT_PIN) else "LOW"
        except Exception as exc:
            log.error("Float switch read error: %s", exc)

    with _state_lock:
        _state.update(new)

    # Persist to DB
    with _state_lock:
        snapshot = dict(_state)
    write_reading(snapshot)

    log.debug("Poll complete: %s", snapshot)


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
# Startup
# ---------------------------------------------------------------------------
init_db()

_thread = threading.Thread(target=_background_loop, daemon=True)
_thread.start()
log.info("Sensor polling thread started (interval=%ds)", POLL_INTERVAL)

# ---------------------------------------------------------------------------
# Flask app
# ---------------------------------------------------------------------------
app = Flask(__name__, static_folder=".", static_url_path="")


@app.route("/")
def index():
    return send_from_directory(".", "code.html")


@app.route("/api/data")
def api_data():
    """Current sensor snapshot."""
    with _state_lock:
        snapshot = dict(_state)
    return jsonify(snapshot)


@app.route("/api/history")
def api_history():
    """
    Last N hours of readings, downsampled to at most 200 points.
    Query param: ?hours=24  (default 24, max 744 = 31 days)
    Returns: { points: [ {ts, temp, humidity, co2, water}, ... ] }
    """
    try:
        hours = min(int(request.args.get("hours", 24)), 744)
    except ValueError:
        hours = 24

    cutoff = (datetime.utcnow() - timedelta(hours=hours)).isoformat()

    try:
        with get_db() as conn:
            rows = conn.execute(
                "SELECT ts, temp, humidity, co2, water FROM readings "
                "WHERE ts >= ? ORDER BY ts ASC",
                (cutoff,),
            ).fetchall()
    except Exception as exc:
        log.error("DB history query error: %s", exc)
        return jsonify({"points": []}), 500

    # Downsample to 200 points max so the browser isn't flooded
    total = len(rows)
    if total > 200:
        step  = total / 200
        rows  = [rows[int(i * step)] for i in range(200)]

    points = [
        {
            "ts":       row["ts"],
            "temp":     row["temp"],
            "humidity": row["humidity"],
            "co2":      row["co2"],
            "water":    row["water"],
        }
        for row in rows
    ]
    return jsonify({"points": points})


@app.route("/api/settings", methods=["GET"])
def get_settings():
    """Return all settings as a flat JSON object."""
    try:
        with get_db() as conn:
            rows = conn.execute("SELECT key, value FROM settings").fetchall()
        return jsonify({row["key"]: row["value"] for row in rows})
    except Exception as exc:
        log.error("DB settings read error: %s", exc)
        return jsonify({}), 500


@app.route("/api/settings", methods=["POST"])
def save_settings():
    """
    Accept JSON body with any subset of setting keys and upsert them.
    Example: { "setpoint": "29", "temp_min": "24", "temp_max": "32" }
    """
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


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    log.info("Starting Incubator Monitor on http://0.0.0.0:5000")
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)