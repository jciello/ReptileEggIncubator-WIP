import sqlite3
import sys
from loguru import logger

# --- 1. Database Initialization ---
DB_FILE = 'incubator.db'

def init_db():
    """Creates the database structure if it doesn't exist."""
    with sqlite3.connect(DB_FILE) as conn:
        cursor = conn.cursor()
        cursor.execute('''CREATE TABLE IF NOT EXISTS incubator_logs
                          (id INTEGER PRIMARY KEY AUTOINCREMENT,
                           timestamp DATETIME DEFAULT CURRENT_TIMESTAMP,
                           level TEXT,
                           log_message TEXT)''')
        conn.commit()

# --- 2. Custom Loguru Database Sink ---
def db_logger_sink(message):
    """
    This function intercepts Loguru messages and writes them 
    directly to the SQLite database.
    """
    # Extract the raw record data from Loguru
    record = message.record
    log_level = record["level"].name
    log_text = record["message"]
    
    # Write to database (Opening/closing connection inside the sink 
    # ensures it plays nicely with Loguru's multi-threading/enqueue=True)
    try:
        with sqlite3.connect(DB_FILE) as conn:
            cursor = conn.cursor()
            cursor.execute('''
                INSERT INTO incubator_logs (level, log_message) 
                VALUES (?, ?)
            ''', (log_level, log_text))
            conn.commit()
    except Exception as e:
        # Fallback to standard error printing if the database write fails
        print(f"Failed to write log to database: {e}", file=sys.stderr)

# --- 3. Configure Loguru ---
init_db()  # Make sure table exists before adding the sink
logger.remove()  # Clear standard configurations

# Sink 1: Print clean logs to the Raspberry Pi terminal window
logger.add(
    sys.stdout, 
    format="{time:YYYY-MM-DD HH:mm:ss} | {level: <8} | {message}", 
    level="INFO"
)

# Sink 2: Automatically save logs to the SQLite database
logger.add(
    db_logger_sink, 
    level="INFO", 
    enqueue=True  # 'enqueue' keeps database writes thread-safe and non-blocking
)

# --- 4. Testing it Out ---
# These messages will print to your terminal AND save to incubator.db simultaneously!
logger.info("Incubator monitoring system has started.")
logger.warning("Temperature is approaching the maximum threshold.")
logger.error("Failed to read data from DHT22 sensor!")

# --- 5. Verify the Database Content ---
print("\n--- Displaying Logs Stored in SQLite ---")
with sqlite3.connect(DB_FILE) as conn:
    cursor = conn.cursor()
    cursor.execute('SELECT * FROM incubator_logs')
    for row in cursor.fetchall():
        print(f"ID: {row[0]} | Time: {row[1]} | Level: {row[2]:<8} | Msg: {row[3]}")
        #test