# Drives the Peltier, exhaust fan, vent and water valve from the sensor readings.

import logging
import threading
import time

import RPi.GPIO as GPIO

from sensor import Sensor
from PID import PID

logger = logging.getLogger(__name__)


class Control:

    _drive_state = "IDLE"

    RPWM_PIN = 12
    LPWM_PIN = 13
    R_EN_PIN = 17
    L_EN_PIN = 18

    EXHAUST_FAN_MOSFET_PIN = 22

    WATER_VALVE_PIN = 26

    VENT_SERVO_PIN = 20

    VALVE_BLOCKED_WHEN_FULL = False

    RELAY_ACTIVE_LOW = True

    VALVE_OPEN_WHEN_ENERGIZED = True

    PWM_FREQUENCY_HZ = 1000

    MIN_DUTY_CYCLE = 0.0
    MAX_DUTY_CYCLE = 90.0

    HEAT_BOOST_BAND_C = 0.5
    HEAT_BOOST_REENTER_C = 1.5

    DEFAULT_TEMP_MIN = 0.0
    DEFAULT_TEMP_MAX = 50.0

    STATUS_LOG_INTERVAL_S = 30.0

    TEMP_HOLD_LAST_GOOD_S = 10.0

    PID_MAX_DT_S = 5.0

    EXHAUST_CHECK_INTERVAL_S = 5.0

    DEFAULT_HUMIDITY_MIN = None
    DEFAULT_HUMIDITY_MAX = None
    DEFAULT_CO2_MAX = None

    WATER_CHECK_INTERVAL_S = 5.0

    LOOP_WATCHDOG_STALE_S = 20.0
    LOOP_WATCHDOG_CHECK_S = 2.0

    PELTIER_DEADBAND_PCT = 3.0

    TEMP_VENT_HYSTERESIS_C       = 0.5
    HUMIDITY_VENT_HYSTERESIS_PCT = 2.0
    CO2_VENT_HYSTERESIS_PPM      = 100.0

    WATER_VALVE_PULSE_S = 0.5

    HUMIDITY_VALVE_COOLDOWN_S = 1800.0

    VENT_SERVO_CLOSED_ANGLE_DEG = 0
    VENT_SERVO_OPEN_ANGLE_DEG = 90

    VENT_SERVO_PWM_FREQUENCY_HZ = 50

    VENT_SERVO_MOVE_TIME_S = 0.8

    VENT_SERVO_REVERSED = False

    VENT_SERVO_MIN_PULSE_MS = 0.5
    VENT_SERVO_MAX_PULSE_MS = 2.5

    VENT_SERVO_DETACH_AFTER_MOVE = True

    VENT_SERVO_SHUTDOWN_HOLD_S = 1.0


    def __init__(self, target_temperature=22.0, control_interval_s=1.0,
                 temp_min=DEFAULT_TEMP_MIN, temp_max=DEFAULT_TEMP_MAX,
                 humidity_min=DEFAULT_HUMIDITY_MIN, humidity_max=DEFAULT_HUMIDITY_MAX,
                 co2_max=DEFAULT_CO2_MAX, sensor=None):
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        GPIO.setup(self.RPWM_PIN, GPIO.OUT)
        GPIO.setup(self.LPWM_PIN, GPIO.OUT)
        GPIO.setup(self.R_EN_PIN, GPIO.OUT)
        GPIO.setup(self.L_EN_PIN, GPIO.OUT)
        GPIO.setup(self.EXHAUST_FAN_MOSFET_PIN, GPIO.OUT, initial=GPIO.LOW)
        _energize_to_close = not self.VALVE_OPEN_WHEN_ENERGIZED
        _active_level = GPIO.LOW if self.RELAY_ACTIVE_LOW else GPIO.HIGH
        _inactive_level = GPIO.HIGH if self.RELAY_ACTIVE_LOW else GPIO.LOW
        GPIO.setup(
            self.WATER_VALVE_PIN, GPIO.OUT,
            initial=_active_level if _energize_to_close else _inactive_level,
        )
        GPIO.setup(self.VENT_SERVO_PIN, GPIO.OUT)

        self.rpwm = GPIO.PWM(self.RPWM_PIN, self.PWM_FREQUENCY_HZ)
        self.lpwm = GPIO.PWM(self.LPWM_PIN, self.PWM_FREQUENCY_HZ)
        self.rpwm.start(0)
        self.lpwm.start(0)

        self._vent_servo_pwm = GPIO.PWM(self.VENT_SERVO_PIN, self.VENT_SERVO_PWM_FREQUENCY_HZ)
        self._vent_servo_pwm.start(self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG))
        time.sleep(self.VENT_SERVO_MOVE_TIME_S)
        if self.VENT_SERVO_DETACH_AFTER_MOVE:
            self._vent_servo_pwm.ChangeDutyCycle(0)

        GPIO.output(self.R_EN_PIN, GPIO.HIGH)
        GPIO.output(self.L_EN_PIN, GPIO.HIGH)

        self._outputs_off()
        self._exhaust_fan_on = False
        self._water_valve_open = False
        self._valve_last_open_mono = float("-inf")
        self.exhaust_fan_off()
        self.water_valve_close()
        self._vent_open = False
        self._shutting_down = False
        self._cleaned_up = False
        self._last_exhaust_check_time = float("-inf")
        self._last_water_check_time = float("-inf")
        self._last_water_level = None
        self._last_humidity_valve_check_time = float("-inf")
        self._valve_pulse_timer = None
        self._valve_pulse_lock = threading.Lock()

        self._owns_sensor = sensor is None
        self.sensor = sensor if sensor is not None else Sensor()

        if temp_min > temp_max:
            raise ValueError(f"temp_min ({temp_min}) must be <= temp_max ({temp_max})")
        if (humidity_min is not None and humidity_max is not None
                and humidity_min > humidity_max):
            raise ValueError(
                f"humidity_min ({humidity_min}) must be <= humidity_max ({humidity_max})"
            )
        self.temp_min = temp_min
        self.temp_max = temp_max
        self.humidity_min = humidity_min
        self.humidity_max = humidity_max
        self.co2_max = co2_max
        self.target_temperature = min(max(target_temperature, temp_min), temp_max)

        self.pid = PID(P=40.0, I=0.5, D=0.0, current_time=time.monotonic())
        self._boost_active = False
        self.pid.setWindup(100.0)
        self.pid.SetPoint = self.target_temperature

        self.control_interval_s = control_interval_s
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._loop_thread = None
        self._watchdog_thread = None
        self._last_loop_progress = time.monotonic()
        self._watchdog_tripped = False
        self._last_vent_state = None
        self._vent_latched = {"hot": False, "humid": False, "co2": False}

        self._last_drive_state = "IDLE"
        self._last_good_temp = None
        self._last_status_log_time = float("-inf")

        logger.info(
            "Peltier control initialized: target=%.1fC range=[%.1f, %.1f]C "
            "max_duty=%.0f%% humidity_min=%s%% humidity_max=%s%% co2_max=%s ppm "
            "vent=CLOSED(assumed)",
            self.target_temperature, self.temp_min, self.temp_max,
            self.MAX_DUTY_CYCLE, self.humidity_min, self.humidity_max, self.co2_max,
        )


    def change_temp(self, new_temp):
        with self._lock:
            clamped = min(max(new_temp, self.temp_min), self.temp_max)
            self.target_temperature = clamped
            self.pid.SetPoint = clamped
            return clamped

    def set_temperature_limits(self, temp_min, temp_max):
        if temp_min > temp_max:
            raise ValueError(f"temp_min ({temp_min}) must be <= temp_max ({temp_max})")
        with self._lock:
            self.temp_min = temp_min
            self.temp_max = temp_max
            clamped = min(max(self.target_temperature, temp_min), temp_max)
            self.target_temperature = clamped
            self.pid.SetPoint = clamped
            return clamped

    def set_humidity_limits(self, humidity_min, humidity_max):
        if (humidity_min is not None and humidity_max is not None
                and humidity_min > humidity_max):
            raise ValueError(
                f"humidity_min ({humidity_min}) must be <= humidity_max ({humidity_max})"
            )
        with self._lock:
            self.humidity_min = humidity_min
            self.humidity_max = humidity_max

    def set_co2_limits(self, co2_max):
        with self._lock:
            self.co2_max = co2_max

    def get_settings_snapshot(self):
        with self._lock:
            return {
                "setpoint":     self.target_temperature,
                "temp_min":     self.temp_min,
                "temp_max":     self.temp_max,
                "humidity_min": self.humidity_min,
                "humidity_max": self.humidity_max,
                "co2_max":      self.co2_max,
            }

    def get_status_snapshot(self, valve_window_s=0.0):
        valve_open = self._water_valve_open or (time.monotonic() - self._valve_last_open_mono) <= valve_window_s
        return {
            "peltier": self._drive_state.lower(),
            "vent":    "open" if self._vent_open else "closed",
            "valve":   "open" if valve_open else "closed",
        }

    # One control cycle. Uses full heat when far below the target, otherwise PID.
    # Positive output heats, negative cools, and small values are ignored (deadband).
    # With no temperature reading, the Peltier is switched off.
    def regulate_temp(self):
        current_temp = self.sensor.get_temperature()

        if current_temp is not None:
            self._last_good_temp = (current_temp, time.monotonic())
        elif (self._last_good_temp is not None
                and time.monotonic() - self._last_good_temp[1] < self.TEMP_HOLD_LAST_GOOD_S):
            current_temp = self._last_good_temp[0]
            logger.debug("Temperature read failed; holding last good %.2fC", current_temp)

        if current_temp is None:
            self._outputs_off()
            self._log_drive_status("IDLE", 0.0, None, self.target_temperature)
            self._update_ventilation(current_temp)
            self._update_water_valve()
            return

        with self._lock:
            target = self.target_temperature
            error = target - current_temp
            if self.HEAT_BOOST_BAND_C is None:
                self._boost_active = False
            elif self._boost_active:
                if error <= self.HEAT_BOOST_BAND_C:
                    self._boost_active = False
            elif error > self.HEAT_BOOST_REENTER_C:
                self._boost_active = True
            boosting = self._boost_active
            now_m = time.monotonic()
            if now_m - self.pid.last_time > self.PID_MAX_DT_S:
                self.pid.last_time = now_m - self.PID_MAX_DT_S
            self.pid.update(current_temp, current_time=now_m)
            if boosting:
                self.pid.ITerm = 0.0
                self.pid.output = self.pid.PTerm
            output = self.pid.output

        if boosting:
            output = self.MAX_DUTY_CYCLE

        if output >= self.PELTIER_DEADBAND_PCT:
            duty_cycle = self._drive_heating(output)
            state = "HEATING"
        elif output <= -self.PELTIER_DEADBAND_PCT:
            duty_cycle = self._drive_cooling(output)
            state = "COOLING"
        else:
            self._outputs_off()
            duty_cycle = 0.0
            state = "IDLE"

        self._update_ventilation(current_temp)
        self._update_water_valve()
        self._log_drive_status(state, duty_cycle, current_temp, target)

    def _update_ventilation(self, current_temp):
        now = time.monotonic()
        if now - self._last_exhaust_check_time < self.EXHAUST_CHECK_INTERVAL_S:
            return
        self._last_exhaust_check_time = now

        current_humidity = self.sensor.get_humidity()
        current_co2 = self.sensor.get_co2()

        too_hot = self._latch("hot", current_temp, self.temp_max, self._temp_hysteresis())
        too_humid = self._latch("humid", current_humidity, self.humidity_max, self.HUMIDITY_VENT_HYSTERESIS_PCT)
        too_much_co2 = self._latch("co2", current_co2, self.co2_max, self.CO2_VENT_HYSTERESIS_PPM)

        vent_state = (too_hot, too_humid, too_much_co2)
        level = logging.INFO if vent_state != self._last_vent_state else logging.DEBUG
        self._last_vent_state = vent_state
        logger.log(
            level,
            "Ventilation check: temp=%s (max=%.1f) humidity=%s (max=%s) "
            "co2=%s (max=%s) -> too_hot=%s too_humid=%s too_much_co2=%s",
            current_temp, self.temp_max, current_humidity,
            self.humidity_max, current_co2, self.co2_max,
            too_hot, too_humid, too_much_co2,
        )

        if too_hot or too_humid or too_much_co2:
            self.exhaust_fan_on()
        else:
            self.exhaust_fan_off()

        if too_humid or too_much_co2:
            self.open_vent()
        else:
            self.close_vent()

    # Narrows the fan's hysteresis when the setpoint is close to temp_max, so the fan
    # can still switch off.
    def _temp_hysteresis(self):
        if self.temp_max is None:
            return self.TEMP_VENT_HYSTERESIS_C
        room = self.temp_max - self.pid.SetPoint
        return min(self.TEMP_VENT_HYSTERESIS_C, max(0.0, room / 2.0))

    # Hysteresis: switches on above the limit and off only once the value has dropped
    # a margin below it, to prevent rapid toggling.
    def _latch(self, name, value, limit, hysteresis):
        if limit is None or value is None:
            self._vent_latched[name] = False
        elif value > limit:
            self._vent_latched[name] = True
        elif value <= limit - hysteresis:
            self._vent_latched[name] = False
        return self._vent_latched[name]

    # Gives a short water pulse when humidity is low, then waits out a cooldown.
    # A LOW water level (or FULL, if configured) blocks the valve.
    def _update_water_valve(self):
        now = time.monotonic()

        if now - self._last_water_check_time >= self.WATER_CHECK_INTERVAL_S:
            self._last_water_check_time = now
            self._last_water_level = self.sensor.get_water()
        water_level = self._last_water_level

        if water_level == 2 and self.VALVE_BLOCKED_WHEN_FULL:
            self._cancel_valve_pulse()
            self.water_valve_close()
            return

        if water_level == 0:
            self._cancel_valve_pulse()
            self.water_valve_close()
            return

        if self._valve_pulse_active():
            return

        if self.humidity_min is None:
            return
        if now - self._last_humidity_valve_check_time < self.HUMIDITY_VALVE_COOLDOWN_S:
            return

        current_humidity = self.sensor.get_humidity()
        if current_humidity is not None and current_humidity < self.humidity_min:
            self._last_humidity_valve_check_time = now
            logger.info(
                "Water valve opening for %.1fs: humidity %.1f%% is below the %.1f%% minimum "
                "(next check in %.0f min)",
                self.WATER_VALVE_PULSE_S, current_humidity, self.humidity_min,
                self.HUMIDITY_VALVE_COOLDOWN_S / 60.0,
            )
            self._pulse_water_valve(self.WATER_VALVE_PULSE_S)

    def _valve_pulse_active(self):
        with self._valve_pulse_lock:
            return self._valve_pulse_timer is not None

    def _pulse_water_valve(self, duration_s):
        with self._valve_pulse_lock:
            if self._valve_pulse_timer is not None or self._shutting_down:
                return
            self.water_valve_open()
            timer = threading.Timer(duration_s, self._end_valve_pulse)
            timer.daemon = True
            self._valve_pulse_timer = timer
            timer.start()

    def _end_valve_pulse(self):
        with self._valve_pulse_lock:
            self._valve_pulse_timer = None
            if not self._cleaned_up:
                self.water_valve_close()

    def _cancel_valve_pulse(self):
        with self._valve_pulse_lock:
            timer, self._valve_pulse_timer = self._valve_pulse_timer, None
        if timer is not None:
            timer.cancel()

    def _log_drive_status(self, state, duty_cycle, current_temp, target):
        now = time.monotonic()

        if current_temp is None:
            logger.warning(
                "Peltier control: no temperature reading available -- "
                "PID is running blind (state=%s, target=%.1fC)",
                state, target,
            )
            return

        changed = state != self._last_drive_state
        due = (now - self._last_status_log_time) >= self.STATUS_LOG_INTERVAL_S
        if not (changed or due):
            return

        log_fn = logger.info
        prefix = (
            "Peltier state changed: %s -> %s" % (self._last_drive_state, state)
            if changed else "Peltier status: %s" % state
        )
        log_fn(
            "%s  temp=%.1fC target=%.1fC error=%+.1fC duty=%.1f%% "
            "fan=%s vent=%s valve=%s",
            prefix, current_temp, target, target - current_temp, duty_cycle,
            "ON" if self._exhaust_fan_on else "OFF",
            "OPEN" if self._vent_open else "CLOSED",
            "OPEN" if self._water_valve_open else "CLOSED",
        )
        self._last_drive_state = state
        self._last_status_log_time = now

    def start(self):
        if self._loop_thread is not None and self._loop_thread.is_alive():
            logger.warning("Control loop already running")
            return

        self._stop_event.clear()
        self._last_loop_progress = time.monotonic()
        self._loop_thread = threading.Thread(target=self._run_loop, daemon=True)
        self._loop_thread.start()
        self._watchdog_thread = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._watchdog_thread.start()
        logger.info(
            "Peltier control loop started (interval=%.1fs)", self.control_interval_s
        )

    def stop(self):
        self._stop_event.set()
        if self._loop_thread is not None:
            self._loop_thread.join(timeout=self.control_interval_s * 2)
        if self._watchdog_thread is not None:
            self._watchdog_thread.join(timeout=self.LOOP_WATCHDOG_CHECK_S * 2)
        logger.info("Peltier control loop stopped")

    def _run_loop(self):
        next_t = time.monotonic()
        while not self._stop_event.is_set():
            try:
                self.regulate_temp()
            except Exception:
                logger.exception("Error in temperature control loop")
            self._last_loop_progress = time.monotonic()
            next_t += self.control_interval_s
            delay = next_t - time.monotonic()
            if delay < 0:
                next_t = time.monotonic()
                delay = 0.0
            self._stop_event.wait(delay)

    # Safety thread: cuts Peltier power if the control loop stops making progress.
    def _watchdog_loop(self):
        while not self._stop_event.wait(self.LOOP_WATCHDOG_CHECK_S):
            stale_s = time.monotonic() - self._last_loop_progress
            if stale_s > self.LOOP_WATCHDOG_STALE_S:
                if not self._watchdog_tripped:
                    self._watchdog_tripped = True
                    logger.error(
                        "Control loop stalled for %.0f s (a sensor read or lock is hung) -- "
                        "cutting the Peltier until it recovers", stale_s,
                    )
                try:
                    self._outputs_off()
                except Exception:
                    logger.exception("Watchdog could not zero the Peltier PWM")
            elif self._watchdog_tripped:
                self._watchdog_tripped = False
                logger.warning("Control loop is running again")


    def _drive_heating(self, output):
        duty_cycle = self._clamp_duty_cycle(output)
        self.lpwm.ChangeDutyCycle(0)
        self.rpwm.ChangeDutyCycle(duty_cycle)
        self._drive_state = "HEATING"
        return duty_cycle

    def _drive_cooling(self, output):
        duty_cycle = self._clamp_duty_cycle(abs(output))
        self.rpwm.ChangeDutyCycle(0)
        self.lpwm.ChangeDutyCycle(duty_cycle)
        self._drive_state = "COOLING"
        return duty_cycle

    def _outputs_off(self):
        self.rpwm.ChangeDutyCycle(0)
        self.lpwm.ChangeDutyCycle(0)
        self._drive_state = "IDLE"

    def _clamp_duty_cycle(self, value):
        return min(max(value, self.MIN_DUTY_CYCLE), self.MAX_DUTY_CYCLE)

    def _set_relay(self, pin, energized):
        if self.RELAY_ACTIVE_LOW:
            GPIO.output(pin, GPIO.LOW if energized else GPIO.HIGH)
        else:
            GPIO.output(pin, GPIO.HIGH if energized else GPIO.LOW)

    def exhaust_fan_on(self):
        if not self._exhaust_fan_on:
            logger.info("Exhaust fan ON")
        GPIO.output(self.EXHAUST_FAN_MOSFET_PIN, GPIO.HIGH)
        self._exhaust_fan_on = True

    def exhaust_fan_off(self):
        if self._exhaust_fan_on:
            logger.info("Exhaust fan OFF")
        GPIO.output(self.EXHAUST_FAN_MOSFET_PIN, GPIO.LOW)
        self._exhaust_fan_on = False

    def _servo_angle_to_duty_cycle(self, angle_deg):
        angle_deg = max(0, min(180, angle_deg))
        if self.VENT_SERVO_REVERSED:
            angle_deg = 180 - angle_deg
        span_ms = self.VENT_SERVO_MAX_PULSE_MS - self.VENT_SERVO_MIN_PULSE_MS
        pulse_ms = self.VENT_SERVO_MIN_PULSE_MS + (angle_deg / 180.0) * span_ms
        period_ms = 1000.0 / self.VENT_SERVO_PWM_FREQUENCY_HZ
        return (pulse_ms / period_ms) * 100.0

    def _move_vent_servo(self, angle_deg, hold_s):
        duty = self._servo_angle_to_duty_cycle(angle_deg)
        self._vent_servo_pwm.ChangeDutyCycle(duty)
        time.sleep(hold_s)
        if self.VENT_SERVO_DETACH_AFTER_MOVE:
            self._vent_servo_pwm.ChangeDutyCycle(0)

    def open_vent(self):
        if self._vent_open or self._shutting_down:
            return
        logger.info("Vent OPENING")
        target_duty_cycle = self._servo_angle_to_duty_cycle(self.VENT_SERVO_OPEN_ANGLE_DEG)
        logger.info(
            "Vent: commanding servo on pin %s to OPEN angle=%d deg (duty=%.2f%%)",
            self.VENT_SERVO_PIN, self.VENT_SERVO_OPEN_ANGLE_DEG, target_duty_cycle,
        )
        self._move_vent_servo(self.VENT_SERVO_OPEN_ANGLE_DEG, self.VENT_SERVO_MOVE_TIME_S)
        self._vent_open = True
        logger.info("Vent OPEN")

    def close_vent(self):
        if not self._vent_open:
            return
        logger.info("Vent CLOSING")
        target_duty_cycle = self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG)
        logger.info(
            "Vent: commanding servo on pin %s to CLOSE angle=%d deg (duty=%.2f%%)",
            self.VENT_SERVO_PIN, self.VENT_SERVO_CLOSED_ANGLE_DEG, target_duty_cycle,
        )
        self._move_vent_servo(self.VENT_SERVO_CLOSED_ANGLE_DEG, self.VENT_SERVO_MOVE_TIME_S)
        self._vent_open = False
        logger.info("Vent CLOSED")

    def _force_close_vent(self):
        try:
            duty = self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG)
            logger.info("Shutdown: forcing vent servo to CLOSED (duty=%.2f%%)", duty)
            self._move_vent_servo(self.VENT_SERVO_CLOSED_ANGLE_DEG, self.VENT_SERVO_SHUTDOWN_HOLD_S)
            self._vent_open = False
        except Exception:
            logger.exception("Error force-closing vent on shutdown")

    def water_valve_open(self):
        if not self._water_valve_open:
            logger.info("Water valve OPEN")
        self._set_relay(self.WATER_VALVE_PIN, self.VALVE_OPEN_WHEN_ENERGIZED)
        self._water_valve_open = True
        self._valve_last_open_mono = time.monotonic()

    def water_valve_close(self):
        if self._water_valve_open:
            logger.info("Water valve CLOSED")
        self._set_relay(self.WATER_VALVE_PIN, not self.VALVE_OPEN_WHEN_ENERGIZED)
        self._water_valve_open = False


    def cleanup(self):
        if self._cleaned_up:
            return
        self._cleaned_up = True
        self._shutting_down = True
        self.stop()
        try:
            self._cancel_valve_pulse()
            self.exhaust_fan_off()
            self.water_valve_close()
            self._force_close_vent()
        except Exception:
            logger.exception("Error turning off fans/water valve/vent")
        try:
            self.rpwm.ChangeDutyCycle(0)
            self.lpwm.ChangeDutyCycle(0)
            self.rpwm.stop()
            self.lpwm.stop()
            self._vent_servo_pwm.stop()
        except Exception:
            logger.exception("Error stopping PWM")
        try:
            GPIO.output(self.R_EN_PIN, GPIO.LOW)
            GPIO.output(self.L_EN_PIN, GPIO.LOW)
        except Exception:
            logger.exception("Error disabling IBT-2 enable pins")
        if self._owns_sensor:
            try:
                self.sensor.cleanup()
            except Exception:
                logger.exception("Error cleaning up sensor")
        GPIO.cleanup([
            self.RPWM_PIN, self.LPWM_PIN, self.R_EN_PIN, self.L_EN_PIN,
            self.EXHAUST_FAN_MOSFET_PIN, self.WATER_VALVE_PIN,
            self.VENT_SERVO_PIN,
        ])

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.cleanup()