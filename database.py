"""
Optional Loguru -> SQLite log sink.

Importing this module has NO side effects any more (it used to create tables,
reconfigure Loguru and insert three test rows on every import). Call
setup_db_logging() once at startup if you want Loguru messages stored in the
`incubator_logs` table; run `python database.py` for a small self-test.

Note: app.py/control.py/sensor.py log through Python's standard `logging`
module, not Loguru, so nothing of theirs lands here unless you bridge the two.
"""
import os
import sqlite3
import sys

from loguru import logger

# Same database file as app.py (override with the INCUBATOR_DB environment variable).
DB_FILE = os.environ.get(
    "INCUBATOR_DB",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "incubator.db"),
)


def init_db():
    """Creates the log table if it doesn't exist."""
    with sqlite3.connect(DB_FILE) as conn:
        conn.execute(
            """CREATE TABLE IF NOT EXISTS incubator_logs
               (id INTEGER PRIMARY KEY AUTOINCREMENT,
                timestamp DATETIME DEFAULT CURRENT_TIMESTAMP,
                level TEXT,
                log_message TEXT)"""
        )


def db_logger_sink(message):
    """Loguru sink: writes each record to SQLite (one short-lived connection per
    message, which plays nicely with enqueue=True's background thread)."""
    record = message.record
    try:
        with sqlite3.connect(DB_FILE, timeout=10) as conn:
            conn.execute(
                "INSERT INTO incubator_logs (level, log_message) VALUES (?, ?)",
                (record["level"].name, record["message"]),
            )
    except Exception as exc:
        print(f"Failed to write log to database: {exc}", file=sys.stderr)


def setup_db_logging(console_level="INFO", db_level="INFO"):
    """Console sink + SQLite sink. Safe to call once at startup."""
    init_db()
    logger.remove()
    logger.add(
        sys.stdout,
        format="{time:YYYY-MM-DD HH:mm:ss} | {level: <8} | {message}",
        level=console_level,
    )
    logger.add(db_logger_sink, level=db_level, enqueue=True)
    return logger


if __name__ == "__main__":
    log = setup_db_logging()
    log.info("Incubator monitoring system has started.")
    log.warning("Temperature is approaching the maximum threshold.")
    log.error("Failed to read data from DHT22 sensor!")
    log.complete()   # flush the enqueue=True background writer before reading back
    print("\n--- Logs stored in SQLite ---")
    with sqlite3.connect(DB_FILE) as conn:
        for row in conn.execute("SELECT * FROM incubator_logs ORDER BY id DESC LIMIT 10"):
            print(f"ID: {row[0]} | Time: {row[1]} | Level: {row[2]:<8} | Msg: {row[3]}")