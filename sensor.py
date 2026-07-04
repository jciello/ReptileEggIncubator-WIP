import Adafruit_DHT
import RPi.GPIO as GPIO
import json
from threading import *
import threading
import time
import random

class Sensor:
    def __init__(self):
        self.temperature = GPIO.input(4)  # Assuming GPIO pin 04 is used for temperature sensor
        self.humidity = Adafruit_DHT.read_retry(22, 4)
        self.co2Levels = GPIO.input(18)  # Assuming GPIO pin 18 is used for CO2 sensor
        self.heartbeat = GPIO.input(19)  # Assuming GPIO pin 19 is used for heartbeat sensor
        self.waterLevel = GPIO.input(20)  # Assuming GPIO pin 20 is used for water level sensor

    def getHumidity(self):
        return self.humidity
    def getTemperature(self):
        return self.temperature
    def getCo2(self):
        return self.co2Levels
    def getHeartbeat(self):
        return self.heartbeat
    def getWater(self):
        return self.waterLevel