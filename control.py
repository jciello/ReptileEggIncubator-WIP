import logging
import threading
import time

import RPi.GPIO as GPIO

from sensor import Sensor
from PID import PID

logger = logging.getLogger(__name__)


class Control:
    """
    Peltier, exhaust fan, vent and water-valve control.

    Peltier: IBT-2 (BTS7960) H-bridge. PWM on RPWM heats, PWM on LPWM cools;
    The Peltier heatsink fans are not controlled by the Pi.

    Exhaust fan: on/off through a low-side IRLZ44N MOSFET on GPIO22 (gate via ~220 ohm,
    ~10k pull-down to GND so it stays off during boot; runs whenever
    temperature, humidity or CO2 exceeds its max, independent of the Peltier, and also
    provides the vent's airflow.

    Water valve: normally-closed brass solenoid on GPIO26 through its own relay board (the
    only relay in the system), so a crash or GPIO release leaves the line closed.
    It is used as a humidity top-up pulse and never opens while the reservoir reads LOW (a FULL reading does not
    block it unless VALVE_BLOCKED_WHEN_FULL is set).

    Vent: SG90 micro servo on GPIO20 (50 Hz PWM, 0.5-2.5 ms = 0-180 deg). It opens when
    humidity or CO2 exceeds its max and deliberately ignores temperature.
    """

    _drive_state = "IDLE"   # what the H-bridge is doing right now: HEATING / COOLING / IDLE (set by the drive helpers)

    RPWM_PIN = 12   # GPIO12 (pin 32) to IBT 2 RPWM (heating direction)
    LPWM_PIN = 13   # GPIO13 (pin 33) to IBT 2 LPWM (cooling direction)
    R_EN_PIN = 17   # GPIO17 (pin 11) to IBT 2 R_EN (enable heating side)
    L_EN_PIN = 18   # GPIO18 (pin 12) to IBT 2 L_EN (enable cooling side)

    EXHAUST_FAN_MOSFET_PIN = 22   # GPIO22 (pin 15) to the exhaust fan's IRLZ44N gate

    WATER_VALVE_PIN = 26  # GPIO26 (pin 37) to the water top up solenoid valve relay

    VENT_SERVO_PIN = 20   # GPIO20 (pin 38) to the vent SG90 signal

    # False: a FULL reading does not stop the valve. The level sensor watches the supply bottle, so FULL only means
    # a fresh refill and the valve must still be able to dispense. Set True to block the valve while FULL
    # (e.g. if the sensor ever watches a tray that must not overflow). LOW always blocks.
    VALVE_BLOCKED_WHEN_FULL = False

    # Flip to False if the relay board is active HIGH.
    RELAY_ACTIVE_LOW = True

    # True for a normally closed valve (energized means open) and False for a normally open one.
    VALVE_OPEN_WHEN_ENERGIZED = True

    # RPi.GPIO PWM is software PWM and can't hold duty at 25 kHz (90% measured ~57%).
    # 1 kHz is accurate enough for a Peltier.
    PWM_FREQUENCY_HZ = 1000

    MIN_DUTY_CYCLE = 0.0
    # Safety cap on duty cycle. Raise only after verifying heatsink/fan sizing at reduced power.
    MAX_DUTY_CYCLE = 90.0

    # While more than this many degC below target, heat at MAX_DUTY_CYCLE and
    # let the PID take over inside the band. None disables the boost.
    HEAT_BOOST_BAND_C = 0.5
    HEAT_BOOST_REENTER_C = 1.5

    # Fallback limits until set_temperature_limits() is called, and deliberately wide.
    DEFAULT_TEMP_MIN = 0.0
    DEFAULT_TEMP_MAX = 50.0

    # Interval for the periodic status log. State changes are always logged immediately.
    STATUS_LOG_INTERVAL_S = 30.0

    # After a failed temperature read, keep using the last good one for this many seconds,
    # then fail safe (outputs off).
    TEMP_HOLD_LAST_GOOD_S = 10.0

    # Longest time step the PID will integrate over. After a sensor dropout the first update would otherwise see a dt
    # covering the whole outage and slam the integral term to its windup limit.
    PID_MAX_DT_S = 5.0

    # Exhaust/vent check interval. Humidity (DHT22, every 30 s) and CO2 (SCD40, every 60 s) are served from the sensor
    # module's caches, so a check is cheap and never touches the hardware; it just sees the freshest cached value.
    EXHAUST_CHECK_INTERVAL_S = 5.0

    # None disables a limit until set_humidity_limits() / set_co2_limits() is called.
    DEFAULT_HUMIDITY_MIN = None
    DEFAULT_HUMIDITY_MAX = None
    DEFAULT_CO2_MAX = None

    # Water level check interval. get_water() now serves the HC-SR04 reader thread's cache (pinged every 10 s), so this
    # no longer blocks the control loop for the ~0.4 s of a 5 ping burst.
    WATER_CHECK_INTERVAL_S = 5.0

    # Control loop watchdog. regulate_temp() can hang inside a sensor read or on a lock held by another thread,
    # which would leave the Peltier PWM frozen at its last duty cycle. If the loop makes no progress for
    # LOOP_WATCHDOG_STALE_S, a separate thread zeroes the Peltier until the loop runs again.
    LOOP_WATCHDOG_STALE_S = 20.0
    LOOP_WATCHDOG_CHECK_S = 2.0

    # The PID output (in % duty) must reach this size before the H-bridge is driven. Around the setpoint the output
    # crosses zero, and without a deadband the Peltier would flip between heating and cooling every cycle.
    PELTIER_DEADBAND_PCT = 3.0

    # Exhaust fan / vent hysteresis. Once a limit has been exceeded the fan and vent stay on until the reading falls this far
    # below it, so a value hovering at the limit does not toggle the fan and move the servo (0.8 s each) every check.
    TEMP_VENT_HYSTERESIS_C       = 0.5   # the effective value is capped by _temp_hysteresis() when temp_max is close to the setpoint
    HUMIDITY_VENT_HYSTERESIS_PCT = 2.0
    CO2_VENT_HYSTERESIS_PPM      = 100.0

    WATER_VALVE_PULSE_S = 0.5

    # Wait after a pulse before checking humidity again
    HUMIDITY_VALVE_COOLDOWN_S = 1800.0   # 30 minutes

    # Vent servo angles in degrees. If the SG90 strains at CLOSED, raise it 2 to 3 degrees.
    VENT_SERVO_CLOSED_ANGLE_DEG = 0
    VENT_SERVO_OPEN_ANGLE_DEG = 90

    # Standard hobby servo PWM frequency
    VENT_SERVO_PWM_FREQUENCY_HZ = 50

    # Hold time at a new angle before the move counts as done.
    VENT_SERVO_MOVE_TIME_S = 0.8

    # Mirrors every angle, so 0 and 180 swap
    VENT_SERVO_REVERSED = False

    # Pulse widths for 0 and 180 degrees.
    VENT_SERVO_MIN_PULSE_MS = 0.5
    VENT_SERVO_MAX_PULSE_MS = 2.5

    # Stop PWM after a move so software timed pulses do not make the servo jitter.
    # Set False if airflow pushes the flap off its stop.
    VENT_SERVO_DETACH_AFTER_MOVE = True

    # Hold time at CLOSED in cleanup() so a weak servo reaches it before the signal stops.
    VENT_SERVO_SHUTDOWN_HOLD_S = 1.0


    def __init__(self, target_temperature=22.0, control_interval_s=1.0,
                 temp_min=DEFAULT_TEMP_MIN, temp_max=DEFAULT_TEMP_MAX,
                 humidity_min=DEFAULT_HUMIDITY_MIN, humidity_max=DEFAULT_HUMIDITY_MAX,
                 co2_max=DEFAULT_CO2_MAX, sensor=None):
        """
        sensor: an existing Sensor to reuse (e.g. app.py's). If omitted, Control creates its own;
        """
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        GPIO.setup(self.RPWM_PIN, GPIO.OUT)
        GPIO.setup(self.LPWM_PIN, GPIO.OUT)
        GPIO.setup(self.R_EN_PIN, GPIO.OUT)
        GPIO.setup(self.L_EN_PIN, GPIO.OUT)
        # Start LOW so the fan can't blip on at boot.
        GPIO.setup(self.EXHAUST_FAN_MOSFET_PIN, GPIO.OUT, initial=GPIO.LOW)
        # Start with the valve line closed.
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
        time.sleep(self.VENT_SERVO_MOVE_TIME_S)  # let it reach the leftmost home position
        if self.VENT_SERVO_DETACH_AFTER_MOVE:
            self._vent_servo_pwm.ChangeDutyCycle(0)

        # Both H bridge halves stay enabled and the direction is set by which PWM channel is driven.
        GPIO.output(self.R_EN_PIN, GPIO.HIGH)
        GPIO.output(self.L_EN_PIN, GPIO.HIGH)

        self._outputs_off()
        self._exhaust_fan_on = False
        self._water_valve_open = False
        self._valve_last_open_mono = float("-inf")   # when the water valve was last energised (for the data log)
        self.exhaust_fan_off()
        self.water_valve_close()
        # assumes the vent starts manually closed.
        self._vent_open = False
        # Set at the start of cleanup() so the loop can't reopen the vent.
        self._shutting_down = False
        self._cleaned_up = False
        self._last_exhaust_check_time = float("-inf")
        self._last_water_check_time = float("-inf")
        self._last_water_level = None
        self._last_humidity_valve_check_time = float("-inf")
        self._valve_pulse_timer = None
        self._valve_pulse_lock = threading.Lock()

        # Only clean up the sensor if Control created it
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

        # Output is Peltier duty cycle in %. P=40 means 1 degC of error = 40% duty, and I can add up to
        # 0.5 * 100 = 50%. D is off (the DS18B20 is noisy).
        # The PID is fed time.monotonic() (immune to NTP clock steps), so its start time must be on the same clock.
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
        self._last_vent_state = None   # (too_hot, too_humid, too_much_co2) at the last ventilation check
        self._vent_latched = {"hot": False, "humid": False, "co2": False}   # see _latch()

        # Last logged drive state and time, for _log_drive_status().
        self._last_drive_state = "IDLE"
        self._last_good_temp = None   # (temp_c, timestamp)
        self._last_status_log_time = float("-inf")

        logger.info(
            "Peltier control initialized: target=%.1fC range=[%.1f, %.1f]C "
            "max_duty=%.0f%% humidity_min=%s%% humidity_max=%s%% co2_max=%s ppm "
            "vent=CLOSED(assumed)",
            self.target_temperature, self.temp_min, self.temp_max,
            self.MAX_DUTY_CYCLE, self.humidity_min, self.humidity_max, self.co2_max,
        )


    def change_temp(self, new_temp):
        """Set the target, clamped to [temp_min, temp_max]; returns the value actually applied."""
        with self._lock:
            clamped = min(max(new_temp, self.temp_min), self.temp_max)
            self.target_temperature = clamped
            self.pid.SetPoint = clamped
            return clamped

    def set_temperature_limits(self, temp_min, temp_max):
        """Set the setpoint range and re-clamp the current target into it; returns the target."""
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
        """
        Set humidity limits. humidity_max drives the exhaust fan and vent; humidity_min drives
        the water valve. None disables that side.
        """
        if (humidity_min is not None and humidity_max is not None
                and humidity_min > humidity_max):
            raise ValueError(
                f"humidity_min ({humidity_min}) must be <= humidity_max ({humidity_max})"
            )
        with self._lock:
            self.humidity_min = humidity_min
            self.humidity_max = humidity_max

    def set_co2_limits(self, co2_max):
        """Set the CO2 ceiling for the exhaust fan and vent; None disables it."""
        with self._lock:
            self.co2_max = co2_max

    def get_settings_snapshot(self):
        """Consistent copy of the limits/setpoint currently in effect (used by the data log)."""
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
        """
        What the actuators are doing right now (used by the data log): Peltier heating/cooling/idle, vent open/closed,
        water valve open/closed. The valve only opens for a ~0.5 s pulse, so the data log passes valve_window_s (its
        write interval): the valve then counts as "open" if it opened at any time within that window, otherwise
        a pulse would almost never be caught by a row.
        """
        valve_open = self._water_valve_open or (time.monotonic() - self._valve_last_open_mono) <= valve_window_s
        return {
            "peltier": self._drive_state.lower(),
            "vent":    "open" if self._vent_open else "closed",
            "valve":   "open" if valve_open else "closed",
        }

    def regulate_temp(self):
        """Read the temperature, update the PID and drive RPWM/LPWM; logs idle/heating/cooling."""
        current_temp = self.sensor.get_temperature()

        if current_temp is not None:
            self._last_good_temp = (current_temp, time.monotonic())
        elif (self._last_good_temp is not None
                and time.monotonic() - self._last_good_temp[1] < self.TEMP_HOLD_LAST_GOOD_S):
            # Brief 1 Wire dropout, so ride through on the last good reading.
            current_temp = self._last_good_temp[0]
            logger.debug("Temperature read failed; holding last good %.2fC", current_temp)

        if current_temp is None:
            # No usable reading, fail safe. PID.update() would raise TypeError on None and skip the
            # cycle, leaving the outputs frozen.
            self._outputs_off()
            self._log_drive_status("IDLE", 0.0, None, self.target_temperature)
            # The fan and valve key off humidity/CO2/water level, not temperature, so keep them running.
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
                    self._boost_active = False      # close enough so the PID takes over
            elif error > self.HEAT_BOOST_REENTER_C:
                self._boost_active = True           # fell far behind so boost again
            boosting = self._boost_active
            now_m = time.monotonic()
            if now_m - self.pid.last_time > self.PID_MAX_DT_S:
                self.pid.last_time = now_m - self.PID_MAX_DT_S
            self.pid.update(current_temp, current_time=now_m)
            if boosting:
                # hold the integral at zero during the boost so it does not overshoot afterward.
                self.pid.ITerm = 0.0
                self.pid.output = self.pid.PTerm
            output = self.pid.output

        # Full power heating until we're within HEAT_BOOST_BAND_C of the target.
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
        """
        Re-evaluate the exhaust fan and the vent (throttled to EXHAUST_CHECK_INTERVAL_S).

          - Fan: ON if temperature > temp_max, humidity > humidity_max or CO2 > co2_max
            (each check only when its limit is set), otherwise OFF.
          - Vent: OPEN if humidity > humidity_max or CO2 > co2_max, otherwise CLOSED.
            Not temperature-gated.
        """
        now = time.monotonic()
        if now - self._last_exhaust_check_time < self.EXHAUST_CHECK_INTERVAL_S:
            return
        self._last_exhaust_check_time = now

        current_humidity = self.sensor.get_humidity()
        current_co2 = self.sensor.get_co2()

        too_hot = self._latch("hot", current_temp, self.temp_max, self._temp_hysteresis())
        too_humid = self._latch("humid", current_humidity, self.humidity_max, self.HUMIDITY_VENT_HYSTERESIS_PCT)
        too_much_co2 = self._latch("co2", current_co2, self.co2_max, self.CO2_VENT_HYSTERESIS_PPM)

        # Log at INFO only when the decision changes or the state is not OK, otherwise DEBUG.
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

        # The vent ignores temperature.
        if too_humid or too_much_co2:
            self.open_vent()
        else:
            self.close_vent()

    def _temp_hysteresis(self):
        """
        TEMP_VENT_HYSTERESIS_C, but never more than half the room between the setpoint and temp_max. The PID holds the
        temperature at the setpoint, so if the fan only released at temp_max - 0.5 and that is at or below the setpoint, one
        excursion above temp_max would keep the fan and vent on for good.
        """
        if self.temp_max is None:
            return self.TEMP_VENT_HYSTERESIS_C
        room = self.temp_max - self.pid.SetPoint
        return min(self.TEMP_VENT_HYSTERESIS_C, max(0.0, room / 2.0))

    def _latch(self, name, value, limit, hysteresis):
        """
        True once value exceeds limit, and it stays True until value drops to limit - hysteresis. A missing reading or
        a disabled limit (None) is "not exceeded" and clears the latch, as before.
        """
        if limit is None or value is None:
            self._vent_latched[name] = False
        elif value > limit:
            self._vent_latched[name] = True
        elif value <= limit - hysteresis:
            self._vent_latched[name] = False
        return self._vent_latched[name]

    def _update_water_valve(self):
        """
        Water top-up valve. When humidity < humidity_min, open the valve for one
        WATER_VALVE_PULSE_S pulse (closed by its own timer), then wait
        HUMIDITY_VALVE_COOLDOWN_S before checking again.

        Never opened while the water level reads LOW (0), or FULL (2) when VALVE_BLOCKED_WHEN_FULL is set, and
        those readings close it immediately. A None reading is treated like OK. The level read is throttled to
        WATER_CHECK_INTERVAL_S.
        """
        now = time.monotonic()

        if now - self._last_water_check_time >= self.WATER_CHECK_INTERVAL_S:
            self._last_water_check_time = now
            self._last_water_level = self.sensor.get_water()
        water_level = self._last_water_level

        if water_level == 2 and self.VALVE_BLOCKED_WHEN_FULL:  # FULL is a hard stop, overrides everything below
            self._cancel_valve_pulse()
            self.water_valve_close()
            return

        if water_level == 0:  # LOW never open the valve (and shut it if it's open)
            self._cancel_valve_pulse()
            self.water_valve_close()
            return

        if self._valve_pulse_active():
            return  # a pulse is in flight so its own timer will close the valve

        # Level 1 (OK) or None means no safety action, so fall through to the humidity logic.
        if self.humidity_min is None:
            return
        if now - self._last_humidity_valve_check_time < self.HUMIDITY_VALVE_COOLDOWN_S:
            return

        current_humidity = self.sensor.get_humidity()
        if current_humidity is not None and current_humidity < self.humidity_min:
            self._last_humidity_valve_check_time = now   # the hour starts only when the valve opens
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
        """Open the valve now and close it again after duration_s, on its own timer."""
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
            if not self._cleaned_up:  # GPIO may already be released
                self.water_valve_close()

    def _cancel_valve_pulse(self):
        with self._valve_pulse_lock:
            timer, self._valve_pulse_timer = self._valve_pulse_timer, None
        if timer is not None:
            timer.cancel()

    def _log_drive_status(self, state, duty_cycle, current_temp, target):
        """Log immediately on a drive-state change, otherwise every STATUS_LOG_INTERVAL_S."""
        now = time.monotonic()

        if current_temp is None:
            # No reading, so the PID is running blind and we always warn.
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
        """Run regulateTemp() on a background thread every control_interval_s."""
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
        """Signal the background loop to stop and wait for it to exit."""
        self._stop_event.set()
        if self._loop_thread is not None:
            self._loop_thread.join(timeout=self.control_interval_s * 2)
        if self._watchdog_thread is not None:
            self._watchdog_thread.join(timeout=self.LOOP_WATCHDOG_CHECK_S * 2)
        logger.info("Peltier control loop stopped")

    def _run_loop(self):
        # Fixed-deadline schedule: the period is control_interval_s from start to start, not interval + however long
        # regulate_temp() took.
        next_t = time.monotonic()
        while not self._stop_event.is_set():
            try:
                self.regulate_temp()
            except Exception:
                logger.exception("Error in temperature control loop")
            self._last_loop_progress = time.monotonic()   # only reached if regulate_temp() came back
            next_t += self.control_interval_s
            delay = next_t - time.monotonic()
            if delay < 0:
                next_t = time.monotonic()   # fell behind: do not burst to catch up
                delay = 0.0
            self._stop_event.wait(delay)

    def _watchdog_loop(self):
        """Cuts the Peltier if _run_loop stops making progress."""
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
                    self._outputs_off()   # no locks needed, it just zeroes both PWM channels
                except Exception:
                    logger.exception("Watchdog could not zero the Peltier PWM")
            elif self._watchdog_tripped:
                self._watchdog_tripped = False
                logger.warning("Control loop is running again")


    def _drive_heating(self, output):
        """PID output > 0 -> drive RPWM only, LPWM held at 0%. Returns the applied duty cycle."""
        duty_cycle = self._clamp_duty_cycle(output)
        self.lpwm.ChangeDutyCycle(0)
        self.rpwm.ChangeDutyCycle(duty_cycle)
        self._drive_state = "HEATING"
        return duty_cycle

    def _drive_cooling(self, output):
        """PID output < 0 -> drive LPWM only, RPWM held at 0%. Returns the applied duty cycle."""
        duty_cycle = self._clamp_duty_cycle(abs(output))
        self.rpwm.ChangeDutyCycle(0)
        self.lpwm.ChangeDutyCycle(duty_cycle)
        self._drive_state = "COOLING"
        return duty_cycle

    def _outputs_off(self):
        """Zero both PWM channels -- no drive in either direction."""
        self.rpwm.ChangeDutyCycle(0)
        self.lpwm.ChangeDutyCycle(0)
        self._drive_state = "IDLE"

    def _clamp_duty_cycle(self, value):
        return min(max(value, self.MIN_DUTY_CYCLE), self.MAX_DUTY_CYCLE)

    def _set_relay(self, pin, energized):
        """Drive the water-valve relay coil, honoring RELAY_ACTIVE_LOW."""
        if self.RELAY_ACTIVE_LOW:
            GPIO.output(pin, GPIO.LOW if energized else GPIO.HIGH)
        else:
            GPIO.output(pin, GPIO.HIGH if energized else GPIO.LOW)

    def exhaust_fan_on(self):
        """Exhaust fan on (MOSFET gate HIGH; does not use RELAY_ACTIVE_LOW)."""
        if not self._exhaust_fan_on:
            logger.info("Exhaust fan ON")
        GPIO.output(self.EXHAUST_FAN_MOSFET_PIN, GPIO.HIGH)
        self._exhaust_fan_on = True

    def exhaust_fan_off(self):
        """Turns the enclosure exhaust fan off (MOSFET gate LOW)."""
        if self._exhaust_fan_on:
            logger.info("Exhaust fan OFF")
        GPIO.output(self.EXHAUST_FAN_MOSFET_PIN, GPIO.LOW)
        self._exhaust_fan_on = False

    def _servo_angle_to_duty_cycle(self, angle_deg):
        """Convert a servo angle (0-180 deg) to a PWM duty cycle in %."""
        angle_deg = max(0, min(180, angle_deg))
        if self.VENT_SERVO_REVERSED:
            angle_deg = 180 - angle_deg
        span_ms = self.VENT_SERVO_MAX_PULSE_MS - self.VENT_SERVO_MIN_PULSE_MS
        pulse_ms = self.VENT_SERVO_MIN_PULSE_MS + (angle_deg / 180.0) * span_ms
        period_ms = 1000.0 / self.VENT_SERVO_PWM_FREQUENCY_HZ
        return (pulse_ms / period_ms) * 100.0

    def _move_vent_servo(self, angle_deg, hold_s):
        """Send the angle's pulse, wait hold_s, then optionally stop the signal to avoid jitter."""
        duty = self._servo_angle_to_duty_cycle(angle_deg)
        self._vent_servo_pwm.ChangeDutyCycle(duty)
        time.sleep(hold_s)
        if self.VENT_SERVO_DETACH_AFTER_MOVE:
            self._vent_servo_pwm.ChangeDutyCycle(0)

    def open_vent(self):
        """Open the vent servo; no-op if already open (avoids blocking the control loop)."""
        if self._vent_open or self._shutting_down:
            return
        logger.info("Vent OPENING")
        target_duty_cycle = self._servo_angle_to_duty_cycle(self.VENT_SERVO_OPEN_ANGLE_DEG)
        # If this logs but the vent does not move, the cause is power, signal or mechanics, not the logic.
        logger.info(
            "Vent: commanding servo on pin %s to OPEN angle=%d deg (duty=%.2f%%)",
            self.VENT_SERVO_PIN, self.VENT_SERVO_OPEN_ANGLE_DEG, target_duty_cycle,
        )
        self._move_vent_servo(self.VENT_SERVO_OPEN_ANGLE_DEG, self.VENT_SERVO_MOVE_TIME_S)
        self._vent_open = True
        logger.info("Vent OPEN")

    def close_vent(self):
        """Close the vent servo; no-op if already closed."""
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
        """
        Shutdown-only close: ignores _vent_open (just an assumption) and always commands CLOSED,
        then holds so the servo gets there before the PWM signal is torn down.
        """
        try:
            duty = self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG)
            logger.info("Shutdown: forcing vent servo to CLOSED (duty=%.2f%%)", duty)
            self._move_vent_servo(self.VENT_SERVO_CLOSED_ANGLE_DEG, self.VENT_SERVO_SHUTDOWN_HOLD_S)
            self._vent_open = False
        except Exception:
            logger.exception("Error force-closing vent on shutdown")

    def water_valve_open(self):
        """Open the water line (energizes the coil for a normally-closed valve)."""
        if not self._water_valve_open:
            logger.info("Water valve OPEN")
        self._set_relay(self.WATER_VALVE_PIN, self.VALVE_OPEN_WHEN_ENERGIZED)
        self._water_valve_open = True
        self._valve_last_open_mono = time.monotonic()

    def water_valve_close(self):
        """Close the water line (de-energizes the coil; also the state if the GPIO is released)."""
        if self._water_valve_open:
            logger.info("Water valve CLOSED")
        self._set_relay(self.WATER_VALVE_PIN, not self.VALVE_OPEN_WHEN_ENERGIZED)
        self._water_valve_open = False


    def cleanup(self):
        """Stop the loop, kill the PWM channels, disable the H-bridge, turn off the exhaust fan, and release GPIO + sensors."""
        if self._cleaned_up:
            return  # atexit and a signal handler can both call this
        self._cleaned_up = True
        self._shutting_down = True  # before stop() because the loop must not reopen the vent
        self.stop()
        try:
            self._cancel_valve_pulse()
            self.exhaust_fan_off()
            self.water_valve_close()
            self._force_close_vent()  # fail safe, so always close, even if _vent_open thinks it's closed
        except Exception:
            logger.exception("Error turning off fans/water valve/vent")
        try:
            # Stopped last because _force_close_vent() still needs the servo PWM.
            self.rpwm.ChangeDutyCycle(0)
            self.lpwm.ChangeDutyCycle(0)
            self.rpwm.stop()
            self.lpwm.stop()
            self._vent_servo_pwm.stop()
        except Exception:
            logger.exception("Error stopping PWM")
        try:
            # Hard cutoff on top of zeroing duty cycle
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
