import atexit
import logging
import os
import queue
import sqlite3
import sys
from contextlib import closing
from logging.handlers import QueueHandler, QueueListener
from datetime import datetime, timedelta, timezone

DB_FILE = os.environ.get(
    "INCUBATOR_DB",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "incubator.db"),
)


def init_db():
    with closing(sqlite3.connect(DB_FILE, timeout=10)) as conn:
        conn.execute("PRAGMA journal_mode=WAL")
        with conn:
            conn.execute(
                """CREATE TABLE IF NOT EXISTS incubator_logs
                   (id INTEGER PRIMARY KEY AUTOINCREMENT,
                    timestamp DATETIME DEFAULT CURRENT_TIMESTAMP,
                    level TEXT,
                    log_message TEXT)"""
            )


def _insert_log(level, message):
    with closing(sqlite3.connect(DB_FILE, timeout=10)) as conn:
        conn.execute("PRAGMA synchronous=NORMAL")
        with conn:
            conn.execute(
                "INSERT INTO incubator_logs (level, log_message) VALUES (?, ?)",
                (level, message),
            )


def purge_old_logs(days):
    cutoff = (datetime.now(timezone.utc) - timedelta(days=days)).strftime("%Y-%m-%d %H:%M:%S")
    with closing(sqlite3.connect(DB_FILE, timeout=10)) as conn:
        with conn:
            return conn.execute("DELETE FROM incubator_logs WHERE timestamp < ?", (cutoff,)).rowcount


class SQLiteLogHandler(logging.Handler):

    def __init__(self, level=logging.INFO):
        super().__init__(level)
        self.setFormatter(logging.Formatter("%(name)s: %(message)s"))

    def emit(self, record):
        try:
            _insert_log(record.levelname, self.format(record))
        except Exception:
            self.handleError(record)


_queue_listener = None


def _stop_queue_listener():
    global _queue_listener
    listener, _queue_listener = _queue_listener, None
    if listener is not None:
        try:
            listener.stop()
        except Exception:
            pass


# Log records are queued and written by a background thread, so a slow SD card
# cannot stall the sensor or control loops.
def setup_stdlib_db_logging(level=None):
    global _queue_listener
    if level is None:
        level = getattr(logging, os.environ.get("INCUBATOR_DB_LOG_LEVEL", "INFO").upper(), logging.INFO)
    init_db()
    root = logging.getLogger()
    for h in root.handlers:
        if getattr(h, "_incubator_db", False):
            return h
    log_queue = queue.SimpleQueue()
    handler = QueueHandler(log_queue)
    handler.setLevel(level)
    handler._incubator_db = True
    _queue_listener = QueueListener(log_queue, SQLiteLogHandler(level), respect_handler_level=True)
    _queue_listener.start()
    atexit.register(_stop_queue_listener)
    root.addHandler(handler)
    return handler


def db_logger_sink(message):
    record = message.record
    try:
        _insert_log(record["level"].name, record["message"])
    except Exception as exc:
        print(f"Failed to write log to database: {exc}", file=sys.stderr)


def setup_db_logging(console_level="INFO", db_level="INFO"):
    from loguru import logger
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
    log.complete()
    print("\n--- Logs stored in SQLite ---")
    with closing(sqlite3.connect(DB_FILE)) as conn:
        for row in conn.execute("SELECT * FROM incubator_logs ORDER BY id DESC LIMIT 10"):
            print(f"ID: {row[0]} | Time: {row[1]} | Level: {row[2]:<8} | Msg: {row[3]}")