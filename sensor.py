import os
import Adafruit_DHT
import RPi.GPIO as GPIO
import glob
from threading import *
import threading
import time
import random

class Sensor:
    def __init__(self):
        GPIO.setmode(GPIO.BCM)
        self.dhtPin = 16
        self.dhtSensor = Adafruit_DHT.DHT22
        
        os.system("sudo modprobe w1-gpio")
        os.system("sudo modprobe w1-therm")
        self.base_dir = '/sys/bus/w1/devices/'

        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
            
            # SCD40 CO2 Sensor sits on the main line alongside the multiplexers
            self.scd40 = adafruit_scd4x.SCD4X(self.i2c)
            self.scd40.start_periodic_measurement()
        except Exception as e:
            print(f"Error initializing basic system line: {e}")
            self.scd40 = None

        # Build an array framework holding 14 individual heartbeat sensors
        self.heartbeat_sensors = [None] * 14
        self.setup_multiplexed_heartbeats()

    def setup_multiplexed_heartbeats(self):
        """
        Configures two TCA9548A multiplexers to spread 14 MAX30105 
        sensors across separate channels, breaking address conflicts.
        """
        try:
            # Multiplexer #1 handles Eggs 0-7 (Default Address 0x70)
            mux1 = adafruit_tca9548a.TCA9548A(self.i2c, address=0x70)
            # Multiplexer #2 handles Eggs 8-13 (Address pin A0 jumpered high -> 0x71)
            mux2 = adafruit_tca9548a.TCA9548A(self.i2c, address=0x71)
            
            for egg_id in range(14):
                # Split channels between the two multiplexer components
                if egg_id < 8:
                    channel_bus = mux1[egg_id]
                else:
                    channel_bus = mux2[egg_id - 8]
                
                # Instantiate individual MAX30105 instances on separate channels
                sensor_instance = adafruit_max30105.MAX30105(channel_bus)
                sensor_instance.setup()
                sensor_instance.set_led_mode(2) # Red + IR 
                
                self.heartbeat_sensors[egg_id] = sensor_instance
                print(f"Successfully mounted Heartbeat Sensor for Egg #{egg_id}")
                
        except Exception as e:
            print(f"Multiplexer configuration failed: {e}")

    def getHumidity(self):
        """Reads DHT22 Humidity sensor"""
        humidity, _ = Adafruit_DHT.read_retry(self.dht_sensor, self.dht_pin)
        return humidity if humidity is not None else 0.0
    
    def getTemperature(self):
        """Reads DS18B20 1-Wire temperature sensor"""
        try:
            device_folders = glob.glob(self.base_dir + '28*')
            if not device_folders:
                return 0.0
            device_file = device_folders[0] + '/w1_slave'
            
            with open(device_file, 'r') as f:
                lines = f.readlines()
            
            if lines[0].strip()[-3:] != 'YES':
                return 0.0
                
            equals_pos = lines[1].find('t=')
            if equals_pos != -1:
                temp_string = lines[1][equals_pos+2:]
                return float(temp_string) / 1000.0
        except Exception:
            return 0.0
        
    def getCo2(self):
        """Reads main-line SCD40 Ambient CO2 level"""
        if self.scd40 is not None and self.scd40.data_ready:
            try:
                # Returns an integer representing PPM
                return self.scd40.CO2
            except Exception:
                return 0.0
        return 0.0
    
    def getHeartbeat(self):
        """
        Fetches the specific IR reflectivity value for a designated egg target.
        egg_id parameters: Choose values ranging from 0 through 13.
        """
        if 0 <= egg_id < 14 and self.heartbeat_sensors[egg_id] is not None:
            try:
                # Returns the individual, independent infrared level for that egg
                return self.heartbeat_sensors[egg_id].ir
            except Exception:
                return 0
        return 0
    
    def getWater(self):
        return self.waterLevel