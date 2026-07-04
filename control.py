import RPi.GPIO as GPIO
import time
from sensor import Sensor
from PID import PID  # Utilizing your imported PID controller

class Control:
    def __init__(self):
        GPIO.setmode(GPIO.BCM)
        
        # Actuator Pins from schematicFinal.png
        self.PWM_PIN = 12       # GPIO12 (Pin 32) -> Controls Power/Duty Cycle
        self.RELAY_K2_PIN = 17  # GPIO17 (Pin 11) -> Controls Peltier Positive Side
        self.RELAY_K1_PIN = 18  # GPIO18 (Pin 12) -> Controls Peltier Negative Side
        
        # Setup pins
        GPIO.setup(self.PWM_PIN, GPIO.OUT)
        GPIO.setup(self.RELAY_K2_PIN, GPIO.OUT)
        GPIO.setup(self.RELAY_K1_PIN, GPIO.OUT)
        
        # Initialize Hardware PWM (Frequency = 25kHz for Peltier is common)
        self.pwm = GPIO.PWM(self.PWM_PIN, 25000)
        self.pwm.start(0)
        
        # Initialize Sensor and Targets
        self.sensor = Sensor()
        self.target_temperature = 22.0 # Default starting target
        
        # Initialize PID Controller (Tune P, I, D constants based on your physical setup)
        self.pid = PID(P=2.0, I=0.1, D=0.05)
        self.pid.SetPoint = self.target_temperature

    def changeTemp(self, new_temp):
        self.target_temperature = new_temp
        self.pid.SetPoint = new_temp

    def regulateTemp(self):
        """
        Uses the PID output to alternate between heating and cooling 
        by driving the SPDT polarity relays and modulating power via PWM.
        """
        current_temp = self.sensor.getTemperature()
        self.pid.update(current_temp)
        output = self.pid.output # PID Output determines effort level
        
        if output > 0:
            # HEATING MODE: Configure H-Bridge / Relay configurations
            GPIO.output(self.RELAY_K2_PIN, GPIO.HIGH)
            GPIO.output(self.RELAY_K1_PIN, GPIO.LOW)
            duty_cycle = min(max(output, 0), 100) # Clamp between 0-100%
            self.pwm.ChangeDutyCycle(duty_cycle)
            
        elif output < 0:
            # COOLING MODE: Invert polarities via the relays
            GPIO.output(self.RELAY_K2_PIN, GPIO.LOW)
            GPIO.output(self.RELAY_K1_PIN, GPIO.HIGH)
            duty_cycle = min(max(abs(output), 0), 100)
            self.pwm.ChangeDutyCycle(duty_cycle)
            
        else:
            self.pwm.ChangeDutyCycle(0)

    def regulateHumidity(self, min_humidity, max_humidity):
        current_humidity = self.sensor.getHumidity()
        # Insert your localized hardware control here if an exhaust fan/humidifier gets added
        pass

    def regulateCo2(self, max_co2):
        current_co2 = self.sensor.getCo2()
        # Insert your localized hardware control here if an intake fan gets added
        pass