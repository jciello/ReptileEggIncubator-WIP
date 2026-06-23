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
        self.heartbeat1 = 0
        self.heartbeat2 = 0
        self.heartbeat3 = 0
        self.heartbeat4 = 0
        self.heartbeat5 = 0
        self.heartbeat6 = 0
        self.heartbeat7 = 0
        self.heartbeat8 = 0
        self.heartbeat9 = 0
        self.heartbeat10 = 0
        self.heartbeat11 = 0
        self.heartbeat12 = 0
        self.heartbeat13 = 0
        self.heartbeat14 = 0

    def getHumidity(self):
        return self.humidity
    def getTemperature(self):
        return self.temperature
    def getCo2(self):
        return self.co2Levels
    def getHeartbeat1(self):
        return self.heartbeat1
    def getHeartbeat2(self):
        return self.heartbeat2  
    def getHeartbeat3(self):
        return self.heartbeat3  
    def getHeartbeat4(self):
        return self.heartbeat4      
    def getHeartbeat5(self):    
        return self.heartbeat5
    def getHeartbeat6(self):
        return self.heartbeat6
    def getHeartbeat7(self):
        return self.heartbeat7
    def getHeartbeat8(self):
        return self.heartbeat8
    def getHeartbeat9(self):
        return self.heartbeat9
    def getHeartbeat10(self):
        return self.heartbeat10
    def getHeartbeat11(self):
        return self.heartbeat11
    def getHeartbeat12(self):
        return self.heartbeat12
    def getHeartbeat13(self):
        return self.heartbeat13
    def getHeartbeat14(self):
        return self.heartbeat14