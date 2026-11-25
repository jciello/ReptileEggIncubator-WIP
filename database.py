"""
Log sink -> SQLite `incubator_logs` table.

Importing this module has no side effects (and does not need Loguru). app.py calls setup_stdlib_db_logging() once at
startup so everything the app, control and sensor modules log through the standard `logging` module is stored in the
database too. The Loguru sink (setup_db_logging) is still here for scripts that use Loguru; `python database.py` runs a
small self-test of it.
"""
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
        conn.execute("PRAGMA journal_mode=WAL")   # persistent; same mode app.py uses, so log writes and readings don't block each other
        with conn:
            conn.execute(
                """CREATE TABLE IF NOT EXISTS incubator_logs
                   (id INTEGER PRIMARY KEY AUTOINCREMENT,
                    timestamp DATETIME DEFAULT CURRENT_TIMESTAMP,
                    level TEXT,
                    log_message TEXT)"""
            )


def _insert_log(level, message):
    # closing() because `with sqlite3.connect()` only commits: it never closes the connection.
    with closing(sqlite3.connect(DB_FILE, timeout=10)) as conn:
        conn.execute("PRAGMA synchronous=NORMAL")   # safe with WAL, far fewer fsyncs on the SD card
        with conn:
            conn.execute(
                "INSERT INTO incubator_logs (level, log_message) VALUES (?, ?)",
                (level, message),
            )


def purge_old_logs(days):
    """Delete log rows older than `days`. CURRENT_TIMESTAMP is UTC in 'YYYY-MM-DD HH:MM:SS' form."""
    cutoff = (datetime.now(timezone.utc) - timedelta(days=days)).strftime("%Y-%m-%d %H:%M:%S")
    with closing(sqlite3.connect(DB_FILE, timeout=10)) as conn:
        with conn:
            return conn.execute("DELETE FROM incubator_logs WHERE timestamp < ?", (cutoff,)).rowcount


class SQLiteLogHandler(logging.Handler):
    """Stores standard-library log records in incubator_logs (traceback text included)."""

    def __init__(self, level=logging.INFO):
        super().__init__(level)
        self.setFormatter(logging.Formatter("%(name)s: %(message)s"))

    def emit(self, record):
        try:
            _insert_log(record.levelname, self.format(record))
        except Exception:
            self.handleError(record)   # prints to stderr; never logs, so it cannot recurse


_queue_listener = None


def _stop_queue_listener():
    """Flush and stop the writer thread. Safe to call more than once (QueueListener.stop() itself is not)."""
    global _queue_listener
    listener, _queue_listener = _queue_listener, None
    if listener is not None:
        try:
            listener.stop()
        except Exception:
            pass


def setup_stdlib_db_logging(level=None):
    """
    Store standard-library log records in incubator_logs, once. Records go through an in-memory queue and a background
    thread does the SQLite write, so a locked database or a slow SD card can never stall the control loop or the I2C
    threads that call logger.info(). The level defaults to INCUBATOR_DB_LOG_LEVEL or INFO; raise it to WARNING to cut
    SD card writes. Returns the handler attached to the root logger.
    """
    global _queue_listener
    if level is None:
        level = getattr(logging, os.environ.get("INCUBATOR_DB_LOG_LEVEL", "INFO").upper(), logging.INFO)
    init_db()
    root = logging.getLogger()
    for h in root.handlers:
        if getattr(h, "_incubator_db", False):
            return h
    log_queue = queue.SimpleQueue()
    handler = QueueHandler(log_queue)   # formats the message (traceback included) before queueing it
    handler.setLevel(level)
    handler._incubator_db = True
    _queue_listener = QueueListener(log_queue, SQLiteLogHandler(level), respect_handler_level=True)
    _queue_listener.start()
    atexit.register(_stop_queue_listener)   # flushes whatever is still queued at shutdown
    root.addHandler(handler)
    return handler


def db_logger_sink(message):
    record = message.record
    try:
        _insert_log(record["level"].name, record["message"])
    except Exception as exc:
        print(f"Failed to write log to database: {exc}", file=sys.stderr)


# Loguru console sink + SQLite sink. Safe to call once at startup
def setup_db_logging(console_level="INFO", db_level="INFO"):
    from loguru import logger   # imported here so the rest of this module works without Loguru installed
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
    with closing(sqlite3.connect(DB_FILE)) as conn:
        for row in conn.execute("SELECT * FROM incubator_logs ORDER BY id DESC LIMIT 10"):
            print(f"ID: {row[0]} | Time: {row[1]} | Level: {row[2]:<8} | Msg: {row[3]}")