import Adafruit_DHT
import json
from threading import *
import threading
import time
import random

class Sensor:
    def __init__(self):
        self.temperature =
        self.humidity = Adafruit_DHT.read_retry(11, 4)
        self.co2Levels =
        self.heartbeat[13] = 
    
    def getHumidity(self):
        return self.humidity
    def getTemperature(self):
        return self.temperature
    def getCo2(self):
        return self.co2Levels
    def getHeartbeat(self):
        return self.co2Levels
        
    def 
