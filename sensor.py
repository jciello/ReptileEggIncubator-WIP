import glob
import logging
import subprocess

import Adafruit_DHT
import RPi.GPIO as GPIO
import board
import busio
import adafruit_scd4x
import adafruit_tca9548a
import adafruit_max30105

logger = logging.getLogger(__name__)


class Sensor:
    """
    Wraps all incubator sensors:
      - DHT22 humidity/temperature
      - DS18B20 1-Wire temperature
      - SCD40 CO2 (I2C main line)
      - 14x MAX30105 heartbeat sensors, spread across two TCA9548A muxes
      - Water level (attach your own probe/ADC in _read_water_level)
    """

    NUM_EGGS = 14
    ONE_WIRE_BASE_DIR = "/sys/bus/w1/devices/"

    def __init__(self):
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        self.dht_pin = 16
        self.dht_sensor = Adafruit_DHT.DHT22

        self._load_onewire_kernel_modules()

        self.i2c = None
        self.scd40 = None
        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
            # SCD40 CO2 sensor sits on the main I2C line alongside the multiplexers
            self.scd40 = adafruit_scd4x.SCD4X(self.i2c)
            self.scd40.start_periodic_measurement()
        except Exception:
            logger.exception("Failed to initialize I2C bus / SCD40 sensor")
            self.scd40 = None

        # 14 individual heartbeat sensors, one per egg
        self.heartbeat_sensors = [None] * self.NUM_EGGS
        if self.i2c is not None:
            self._setup_multiplexed_heartbeats()
        else:
            logger.warning("Skipping heartbeat sensor setup: no I2C bus available")

        # Water level: replace with a real read (e.g. ADC/float switch) in
        # _read_water_level(). Cached here so getWater() always has a value.
        self.waterLevel = 0.0

    def _load_onewire_kernel_modules(self):
        for module in ("w1-gpio", "w1-therm"):
            try:
                subprocess.run(
                    ["sudo", "modprobe", module], check=True, capture_output=True
                )
            except (subprocess.CalledProcessError, FileNotFoundError):
                logger.exception("Failed to load kernel module: %s", module)

    def _setup_multiplexed_heartbeats(self):
        """
        Configures two TCA9548A multiplexers to spread 14 MAX30105
        sensors across separate channels, avoiding I2C address conflicts.
        """
        try:
            # Mux #1 handles eggs 0-7 (default address 0x70)
            mux1 = adafruit_tca9548a.TCA9548A(self.i2c, address=0x70)
            # Mux #2 handles eggs 8-13 (A0 jumpered high -> 0x71)
            mux2 = adafruit_tca9548a.TCA9548A(self.i2c, address=0x71)
        except Exception:
            logger.exception("Multiplexer initialization failed")
            return

        for egg_id in range(self.NUM_EGGS):
            channel_bus = mux1[egg_id] if egg_id < 8 else mux2[egg_id - 8]
            try:
                sensor_instance = adafruit_max30105.MAX30105(channel_bus)
                sensor_instance.setup()
                sensor_instance.set_led_mode(2)  # Red + IR
                self.heartbeat_sensors[egg_id] = sensor_instance
                logger.info("Mounted heartbeat sensor for egg #%d", egg_id)
            except Exception:
                logger.exception("Failed to mount heartbeat sensor for egg #%d", egg_id)
                self.heartbeat_sensors[egg_id] = None

    def get_humidity(self):
        """Reads DHT22 humidity sensor. Returns 0.0 on failure."""
        try:
            humidity, _ = Adafruit_DHT.read_retry(self.dht_sensor, self.dht_pin)
            return humidity if humidity is not None else 0.0
        except Exception:
            logger.exception("Failed to read humidity")
            return 0.0

    def get_temperature(self):
        """Reads DS18B20 1-Wire temperature sensor. Returns 0.0 on failure."""
        try:
            device_folders = glob.glob(self.ONE_WIRE_BASE_DIR + "28*")
            if not device_folders:
                return 0.0
            device_file = device_folders[0] + "/w1_slave"

            with open(device_file, "r") as f:
                lines = f.readlines()

            if len(lines) < 2 or lines[0].strip()[-3:] != "YES":
                return 0.0

            equals_pos = lines[1].find("t=")
            if equals_pos == -1:
                return 0.0

            temp_string = lines[1][equals_pos + 2:]
            return float(temp_string) / 1000.0
        except Exception:
            logger.exception("Failed to read 1-Wire temperature")
            return 0.0

    def get_co2(self):
        """Reads main-line SCD40 ambient CO2 level (ppm). Returns 0.0 on failure."""
        if self.scd40 is None:
            return 0.0
        try:
            if self.scd40.data_ready:
                return self.scd40.CO2
        except Exception:
            logger.exception("Failed to read CO2")
        return 0.0

    def get_heartbeat(self, egg_id):
        """
        Fetches the IR reflectivity value for a designated egg target.
        egg_id: integer in range [0, 13].
        Returns 0 if the id is out of range or the sensor is unavailable.
        """
        if not (0 <= egg_id < self.NUM_EGGS):
            logger.warning("getHeartbeat called with invalid egg_id=%s", egg_id)
            return 0

        sensor_instance = self.heartbeat_sensors[egg_id]
        if sensor_instance is None:
            return 0

        try:
            return sensor_instance.ir
        except Exception:
            logger.exception("Failed to read heartbeat sensor for egg #%d", egg_id)
            return 0

    def get_water(self):
        """Returns the last-known water level. See _read_water_level to wire up real hardware."""
        return self.waterLevel

    def _read_water_level(self):
        """Placeholder: implement a real read (ADC channel / float switch / etc.) and
        call this from a polling loop to keep self.waterLevel current."""
        raise NotImplementedError("Wire up your water level sensor here")

    def cleanup(self):
        """Stop periodic measurements and release the I2C bus cleanly."""
        if self.scd40 is not None:
            try:
                self.scd40.stop_periodic_measurement()
            except Exception:
                logger.exception("Failed to stop SCD40 periodic measurement")
        if self.i2c is not None:
            try:
                self.i2c.deinit()
            except Exception:
                logger.exception("Failed to deinit I2C bus")