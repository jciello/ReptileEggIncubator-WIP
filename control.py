import RPi.GPIO as GPIO
import time
import sys
import getopt
from PID import PID
from sensor import Sensor

class Control:
    def __init__(self):
        self.self.sensor = Sensor()
        self.temperature = self.sensor.getTemperature()
        self.humidity = self.sensor.getHumidity()
        self.co2Levels = self.sensor.getCo2()
        self.heartbeat = self.sensor.getHeartbeat()
        self.waterLevel = self.sensor.getWater()
        self.target_temperature = 0
        self.min_humidity = 0
        self.max_humidity = 0
        self.max_co2 = 0
        self.min_water = 0
        
    def changeTemp(self, new_temp):
        new_temp = 0
        self.target_temperature = new_temp

    def regulateTemp(self, target_temp):
        if self.temperature < (target_temp + 0.5):
            pass
        elif self.temperature > (target_temp - 0.5):
            pass
        else:
            pass

    def regulateHumidity(self, min_humidity, max_humidity):
        if self.humidity < min_humidity:
            pass
        elif self.humidity > max_humidity:
            pass
        else:
            pass

    def regulateCo2(self, max_co2):
        if self.co2Levels > max_co2:
            pass
        else:
            pass

    def regulateWater(self, min_water):
        if self.waterLevel < min_water:
            pass
        else:
            pass
