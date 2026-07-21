import logging
import threading
import time

import RPi.GPIO as GPIO

from sensor import Sensor
from PID import PID  # local PID controller: exposes SetPoint, update(feedback), output

logger = logging.getLogger(__name__)


class Control:
    # Actuator pins, from schematicFinal.png
    PWM_PIN = 12        # GPIO12 (pin 32) -> power / duty cycle
    RELAY_K2_PIN = 17   # GPIO17 (pin 11) -> Peltier positive side
    RELAY_K1_PIN = 18   # GPIO18 (pin 12) -> Peltier negative side

    PWM_FREQUENCY_HZ = 25000  # 25 kHz is a common Peltier drive frequency
    MAX_DUTY_CYCLE = 100.0
    MIN_DUTY_CYCLE = 0.0

    def __init__(self, target_temperature=22.0, control_interval_s=1.0):
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        GPIO.setup(self.PWM_PIN, GPIO.OUT)
        GPIO.setup(self.RELAY_K2_PIN, GPIO.OUT)
        GPIO.setup(self.RELAY_K1_PIN, GPIO.OUT)

        self.pwm = GPIO.PWM(self.PWM_PIN, self.PWM_FREQUENCY_HZ)
        self.pwm.start(0)
        self._relays_off()

        self.sensor = Sensor()
        self.target_temperature = target_temperature

        # Tune P, I, D to your physical setup.
        self.pid = PID(P=2.0, I=0.1, D=0.05)
        self.pid.SetPoint = self.target_temperature

        self.control_interval_s = control_interval_s
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._loop_thread = None

    # --- Public control API -------------------------------------------------

    def change_temp(self, new_temp):
        with self._lock:
            self.target_temperature = new_temp
            self.pid.SetPoint = new_temp

    def regulate_temp(self):
        """
        Reads the current temperature, updates the PID controller, and drives
        the SPDT polarity relays + PWM duty cycle accordingly. Safe to call
        directly (e.g. from your own loop) or let start()/stop() run it for you.
        """
        current_temp = self.sensor.get_temperature()

        with self._lock:
            self.pid.update(current_temp)
            output = self.pid.output

        if output > 0:
            self._drive_heating(output)
        elif output < 0:
            self._drive_cooling(output)
        else:
            self._relays_off()
            self.pwm.ChangeDutyCycle(0)

    def regulate_humidity(self, min_humidity, max_humidity):
        current_humidity = self.sensor.get_humidity()
        # Hook up an exhaust fan / humidifier here if one gets added.
        return current_humidity

    def regulate_co2(self, max_co2):
        current_co2 = self.sensor.get_co2()
        # Hook up an intake fan here if one gets added.
        return current_co2

    # --- Background loop management -----------------------------------------

    def start(self):
        """Run regulateTemp() on a background thread every control_interval_s."""
        if self._loop_thread is not None and self._loop_thread.is_alive():
            logger.warning("Control loop already running")
            return

        self._stop_event.clear()
        self._loop_thread = threading.Thread(target=self._run_loop, daemon=True)
        self._loop_thread.start()

    def stop(self):
        """Signal the background loop to stop and wait for it to exit."""
        self._stop_event.set()
        if self._loop_thread is not None:
            self._loop_thread.join(timeout=self.control_interval_s * 2)

    def _run_loop(self):
        while not self._stop_event.is_set():
            try:
                self.regulate_temp()
            except Exception:
                logger.exception("Error in temperature control loop")
            self._stop_event.wait(self.control_interval_s)

    # --- Internal helpers ----------------------------------------------------

    def _drive_heating(self, output):
        GPIO.output(self.RELAY_K2_PIN, GPIO.HIGH)
        GPIO.output(self.RELAY_K1_PIN, GPIO.LOW)
        duty_cycle = self._clamp_duty_cycle(output)
        self.pwm.ChangeDutyCycle(duty_cycle)

    def _drive_cooling(self, output):
        GPIO.output(self.RELAY_K2_PIN, GPIO.LOW)
        GPIO.output(self.RELAY_K1_PIN, GPIO.HIGH)
        duty_cycle = self._clamp_duty_cycle(abs(output))
        self.pwm.ChangeDutyCycle(duty_cycle)

    def _relays_off(self):
        GPIO.output(self.RELAY_K2_PIN, GPIO.LOW)
        GPIO.output(self.RELAY_K1_PIN, GPIO.LOW)

    def _clamp_duty_cycle(self, value):
        return min(max(value, self.MIN_DUTY_CYCLE), self.MAX_DUTY_CYCLE)

    # --- Lifecycle -------------------------------------------------------------

    def cleanup(self):
        """Stop the loop, kill PWM, de-energize relays, and release GPIO + sensors."""
        self.stop()
        try:
            self.pwm.ChangeDutyCycle(0)
            self.pwm.stop()
        except Exception:
            logger.exception("Error stopping PWM")
        self._relays_off()
        try:
            self.sensor.cleanup()
        except Exception:
            logger.exception("Error cleaning up sensor")
        GPIO.cleanup([self.PWM_PIN, self.RELAY_K1_PIN, self.RELAY_K2_PIN])

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.cleanup()