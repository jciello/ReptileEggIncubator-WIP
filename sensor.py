import Adafruit_DHT
import json
from threading import *
import threading
import time
import random

class Sensor:
    def __init__(self):
        self.temperature = 0
        self.humidity = Adafruit_DHT.read_retry(11, 4)
        self.co2Levels = 0
        self.heartbeat = [0] * 14  # Assuming 14 heartbeat readings

    def getHumidity(self):
        return self.humidity
    def getTemperature(self):
        return self.temperature
    def getCo2(self):
        return self.co2Levels
    def getHeartbeat(self):
        return self.co2Levels   
