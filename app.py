"""
Reptile Incubator Monitor — Flask backend
Reads DHT22, MH-Z19B, and a float switch; serves /api/data as JSON.
Binds to 0.0.0.0:5000 so any device on the LAN can reach the dashboard.
"""

import logging
import time
import threading

from flask import Flask, jsonify, send_from_directory
import board
import adafruit_dht
import RPi.GPIO as GPIO
import mh_z19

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
# Hardware configuration
# ---------------------------------------------------------------------------
DHT_PIN = board.D4          # GPIO 4 — DHT22 data line
FLOAT_PIN = 17              # GPIO 17 — float switch (HIGH = OK, LOW = LOW)

GPIO.setmode(GPIO.BCM)
GPIO.setup(FLOAT_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)

dht_sensor = adafruit_dht.DHT22(DHT_PIN, use_pulseio=False)

# ---------------------------------------------------------------------------
# Shared state — last known good values
# ---------------------------------------------------------------------------
_state = {
    "temp":     28.0,   # °C
    "humidity": 65.0,   # %
    "co2":      450,    # PPM
    "water":    "OK",   # "OK" | "LOW" | "FULL"
}
_state_lock = threading.Lock()

# ---------------------------------------------------------------------------
# Sensor polling (runs in a background thread every 5 s)
# ---------------------------------------------------------------------------
POLL_INTERVAL = 5  # seconds


def _read_sensors():
    """Read all sensors; update _state with any successfully-read values."""
    new = {}

    # --- DHT22: temperature + humidity ---
    try:
        temp = dht_sensor.temperature      # float °C
        hum  = dht_sensor.humidity         # float %
        if temp is not None and hum is not None:
            new["temp"]     = round(float(temp), 1)
            new["humidity"] = round(float(hum),  1)
        else:
            log.warning("DHT22 returned None — keeping last known value")
    except RuntimeError as exc:
        # adafruit_dht raises RuntimeError on transient read failures
        log.error("DHT22 read error: %s", exc)
    except Exception as exc:
        log.error("DHT22 unexpected error: %s", exc)

    # --- MH-Z19B: CO2 PPM ---
    try:
        result = mh_z19.read_all()
        if result and "co2" in result:
            new["co2"] = int(result["co2"])
        else:
            log.warning("MH-Z19B returned no data — keeping last known value")
    except Exception as exc:
        log.error("MH-Z19B read error: %s", exc)

    # --- Float switch: water level ---
    try:
        pin_high = GPIO.input(FLOAT_PIN)
        new["water"] = "OK" if pin_high else "LOW"
    except Exception as exc:
        log.error("Float switch read error: %s", exc)

    # Merge into shared state
    with _state_lock:
        _state.update(new)

    log.debug("Sensor poll complete: %s", _state)


def _poll_loop():
    while True:
        _read_sensors()
        time.sleep(POLL_INTERVAL)


# Start background polling thread
_thread = threading.Thread(target=_poll_loop, daemon=True)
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
    with _state_lock:
        snapshot = dict(_state)
    return jsonify(snapshot)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    log.info("Starting Incubator Monitor on http://0.0.0.0:5000")
    # debug=False is important in production; threaded=True lets the sensor
    # thread and the request handler coexist safely.
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)