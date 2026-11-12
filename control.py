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
    R_EN/L_EN stay HIGH in normal operation (cleanup() pulls them LOW).
      RPWM GPIO12, LPWM GPIO13, R_EN GPIO17, L_EN GPIO18; logic VCC/GND from the Pi,
      B+/B- from a separate Peltier supply, M+/M- to the Peltier.
    The Peltier heatsink fans are not controlled by the Pi.

    Exhaust fan: on/off through a low-side IRLZ44N MOSFET on GPIO22 (gate via ~220 ohm,
    ~10k pull-down to GND so it stays off during boot; source to common GND; drain to
    fan (-); fan (+) to its own 12V supply; flyback diode across the fan). It runs whenever
    temperature, humidity or CO2 exceeds its max, independent of the Peltier, and also
    provides the vent's airflow.

    Water valve: normally-closed brass solenoid on GPIO26 through its own relay board (the
    only relay in the system), so a crash or GPIO release leaves the line closed. Set
    VALVE_OPEN_WHEN_ENERGIZED = False for a normally-open valve and RELAY_ACTIVE_LOW = False
    for an active-HIGH relay board. On a gravity-fed reservoir use a direct-acting (0 bar)
    valve, and put a flyback diode across a DC coil. See _update_water_valve() for its two
    jobs: a humidity top-up pulse, and never opening while the reservoir reads LOW or FULL.

    Vent: SG90 micro servo on GPIO20 (50 Hz PWM, 0.5-2.5 ms = 0-180 deg). It opens when
    humidity or CO2 exceeds its max and deliberately ignores temperature. The servo is weak
    and the flap position isn't verified, so confirm it can move your flap. Power it from a
    separate 5V supply (1A+, common GND, 470-1000uF capacitor near the servo), not the Pi's
    5V rail. The vent is assumed to be manually closed at startup.
    """

    RPWM_PIN = 12   # GPIO12 (pin 32) -> IBT-2 RPWM (heating direction)
    LPWM_PIN = 13   # GPIO13 (pin 33) -> IBT-2 LPWM (cooling direction)
    R_EN_PIN = 17   # GPIO17 (pin 11) -> IBT-2 R_EN (enable heating side)
    L_EN_PIN = 18   # GPIO18 (pin 12) -> IBT-2 L_EN (enable cooling side)

    EXHAUST_FAN_MOSFET_PIN = 22   # GPIO22 (pin 15) -> exhaust fan's IRLZ44N gate (via series resistor)

    WATER_VALVE_PIN = 26  # GPIO26 (pin 37) -> water top-up solenoid valve relay (the only relay left)

    VENT_SERVO_PIN = 20   # GPIO20 (pin 38) -> vent SG90 signal


    # Flip to False if the relay board is active-HIGH.
    RELAY_ACTIVE_LOW = True

    # True for a normally-closed valve (energized = open); False for normally-open.
    VALVE_OPEN_WHEN_ENERGIZED = True

    # RPi.GPIO PWM is software PWM and can't hold duty at 25 kHz (90% measured ~57%); 1 kHz is
    # accurate enough for a Peltier. For true 25 kHz use hardware PWM (pigpio).
    PWM_FREQUENCY_HZ = 1000

    MIN_DUTY_CYCLE = 0.0
    # Safety cap on duty cycle; raise only after verifying heatsink/fan sizing at reduced power.
    MAX_DUTY_CYCLE = 90.0

    # While more than this many degC below target, heat at MAX_DUTY_CYCLE; the PID takes over
    # inside the band. None disables the boost.
    HEAT_BOOST_BAND_C = 0.5
    HEAT_BOOST_REENTER_C = 1.5

    # Fallback limits until set_temperature_limits() is called; deliberately wide.
    DEFAULT_TEMP_MIN = 0.0
    DEFAULT_TEMP_MAX = 50.0

    # Periodic status-log interval; state changes are always logged immediately.
    STATUS_LOG_INTERVAL_S = 30.0

    # After a failed temperature read, keep using the last good one for this many seconds,
    # then fail safe (outputs off).
    TEMP_HOLD_LAST_GOOD_S = 10.0

    # Exhaust/vent check interval. Matches app.py's poll cadence; the DHT22 shouldn't be polled faster.
    EXHAUST_CHECK_INTERVAL_S = 5.0

    # None disables a limit until set_humidity_limits() / set_co2_limits() is called.
    DEFAULT_HUMIDITY_MIN = None
    DEFAULT_HUMIDITY_MAX = None
    DEFAULT_CO2_MAX = None

    # Water-level check interval (same reasoning as EXHAUST_CHECK_INTERVAL_S).
    WATER_CHECK_INTERVAL_S = 5.0

    # Control-loop watchdog: regulate_temp() can hang inside a sensor read or on a lock held by another thread,
    # which would leave the Peltier PWM frozen at its last duty cycle. If the loop makes no progress for
    # LOOP_WATCHDOG_STALE_S, a separate thread zeroes the Peltier until the loop runs again.
    # A normal pass takes a few seconds at most, so 20 s never trips in healthy operation.
    LOOP_WATCHDOG_STALE_S = 20.0
    LOOP_WATCHDOG_CHECK_S = 2.0

    HUMIDITY_VALVE_BURST_S = 2.0   # legacy: no longer used, see WATER_VALVE_PULSE_S

    # Valve-open time per pulse (humidity top-up and low-level refill). Closed by its own timer, so
    # sub-second values are accurate. Don't go below ~0.1 s.
    WATER_VALVE_PULSE_S = 0.5

    # Wait after a pulse before re-checking humidity; evaporation and the DHT22 lag well behind the valve.
    HUMIDITY_VALVE_COOLDOWN_S = 3600.0

    # Vent servo angles in degrees (0 = left-most). If the SG90 strains at CLOSED, raise it 2-3 degrees.
    VENT_SERVO_CLOSED_ANGLE_DEG = 0
    VENT_SERVO_OPEN_ANGLE_DEG = 90

    # Standard hobby-servo PWM frequency; don't tune.
    VENT_SERVO_PWM_FREQUENCY_HZ = 50

    # Hold time at a new angle before the move counts as done.
    VENT_SERVO_MOVE_TIME_S = 0.8

    # Mirrors every angle (0 <-> 180) if the linkage ends up the other way round.
    VENT_SERVO_REVERSED = False

    # Pulse widths for 0 and 180 degrees. Calibrate if the swing isn't a clean 90 degrees
    # (many SG90 clones span only ~0.6-2.4 ms).
    VENT_SERVO_MIN_PULSE_MS = 0.5
    VENT_SERVO_MAX_PULSE_MS = 2.5

    # Stop PWM after a move so software-timed pulses do not make the servo jitter.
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
        don't do that alongside app.py, as two instances would fight over the same hardware.
        """
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        GPIO.setup(self.RPWM_PIN, GPIO.OUT)
        GPIO.setup(self.LPWM_PIN, GPIO.OUT)
        GPIO.setup(self.R_EN_PIN, GPIO.OUT)
        GPIO.setup(self.L_EN_PIN, GPIO.OUT)
        # Start LOW so the fan can't blip on at boot.
        GPIO.setup(self.EXHAUST_FAN_MOSFET_PIN, GPIO.OUT, initial=GPIO.LOW)
        # Start with the valve line closed (a bare GPIO.setup() would leave an active-LOW relay energized).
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

        # Start the servo at the CLOSED angle; no PWM signal would leave it limp.
        self._vent_servo_pwm = GPIO.PWM(self.VENT_SERVO_PIN, self.VENT_SERVO_PWM_FREQUENCY_HZ)
        self._vent_servo_pwm.start(self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG))
        time.sleep(self.VENT_SERVO_MOVE_TIME_S)  # let it reach the left-most home position
        if self.VENT_SERVO_DETACH_AFTER_MOVE:
            self._vent_servo_pwm.ChangeDutyCycle(0)

        # Both H-bridge halves stay enabled; direction is set by which PWM channel is driven.
        GPIO.output(self.R_EN_PIN, GPIO.HIGH)
        GPIO.output(self.L_EN_PIN, GPIO.HIGH)

        self._outputs_off()
        self._exhaust_fan_on = False
        self._water_valve_open = False
        self.exhaust_fan_off()
        self.water_valve_close()
        # Open-loop: assumes the vent starts manually closed.
        self._vent_open = False
        # Set at the start of cleanup() so the loop can't re-open the vent.
        self._shutting_down = False
        self._cleaned_up = False
        self._last_exhaust_check_time = 0.0
        self._last_water_check_time = 0.0
        self._last_water_level = None
        self._humidity_valve_burst_active = False
        self._humidity_valve_burst_started_at = 0.0
        self._last_humidity_valve_check_time = 0.0
        self._valve_pulse_timer = None
        self._valve_pulse_lock = threading.Lock()

        # Only clean up the sensor if Control created it; a shared one belongs to its creator.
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

        # Output is Peltier duty cycle in %: P=20 means 1 degC of error = 20% duty, and I can add up to
        # 0.3 * 100 = 30%. D is off (the DS18B20 is noisy).
        self.pid = PID(P=40.0, I=0.5, D=0.0)
        self._boost_active = False
        self.pid.setWindup(100.0)
        self.pid.SetPoint = self.target_temperature

        self.control_interval_s = control_interval_s
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._loop_thread = None
        self._watchdog_thread = None
        self._last_loop_progress = time.time()
        self._watchdog_tripped = False
        self._last_vent_state = None   # (too_hot, too_humid, too_much_co2) at the last ventilation check

        # Last logged drive state and time, for _log_drive_status().
        self._last_drive_state = "IDLE"
        self._last_good_temp = None   # (temp_c, timestamp)
        self._last_status_log_time = 0.0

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

    def regulate_temp(self):
        """Read the temperature, update the PID and drive RPWM/LPWM; logs idle/heating/cooling."""
        current_temp = self.sensor.get_temperature()

        if current_temp is not None:
            self._last_good_temp = (current_temp, time.time())
        elif (self._last_good_temp is not None
                and time.time() - self._last_good_temp[1] < self.TEMP_HOLD_LAST_GOOD_S):
            # Brief 1-Wire dropout: ride through on the last good reading.
            current_temp = self._last_good_temp[0]
            logger.debug("Temperature read failed; holding last good %.2fC", current_temp)

        if current_temp is None:
            # No usable reading: fail safe. PID.update() would raise TypeError on None and skip the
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
                    self._boost_active = False      # close enough: PID takes over
            elif error > self.HEAT_BOOST_REENTER_C:
                self._boost_active = True           # fell far behind: boost again
            boosting = self._boost_active
            self.pid.update(current_temp)
            if boosting:
                # Anti-windup: hold the integral at zero during the boost so it does not overshoot afterward.
                self.pid.ITerm = 0.0
                self.pid.output = self.pid.PTerm
            output = self.pid.output

        # Full-power heating until we're within HEAT_BOOST_BAND_C of the target.
        if boosting:
            output = self.MAX_DUTY_CYCLE

        if output > 0:
            duty_cycle = self._drive_heating(output)
            state = "HEATING"
        elif output < 0:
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
        now = time.time()
        if now - self._last_exhaust_check_time < self.EXHAUST_CHECK_INTERVAL_S:
            return
        self._last_exhaust_check_time = now

        current_humidity = self.sensor.get_humidity()
        current_co2 = self.sensor.get_co2()

        too_hot = current_temp is not None and current_temp > self.temp_max
        too_humid = (
            self.humidity_max is not None
            and current_humidity is not None
            and current_humidity > self.humidity_max
        )
        too_much_co2 = (
            self.co2_max is not None
            and current_co2 is not None
            and current_co2 > self.co2_max
        )

        # Log at INFO only when the decision changes; the every-5-s repeats go to DEBUG (a limit shown as
        # None is disabled).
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

    def _update_water_valve(self):
        """
        Water top-up valve. When humidity < humidity_min, open the valve for one
        WATER_VALVE_PULSE_S pulse (closed by its own timer), then wait
        HUMIDITY_VALVE_COOLDOWN_S before checking again.

        Never opened while the water level reads LOW (0) or FULL (2), and either reading closes
        it immediately. A None reading is treated like OK. The level read is throttled to
        WATER_CHECK_INTERVAL_S.
        """
        now = time.time()

        if now - self._last_water_check_time >= self.WATER_CHECK_INTERVAL_S:
            self._last_water_check_time = now
            self._last_water_level = self.sensor.get_water()
        water_level = self._last_water_level

        if water_level == 2:  # FULL -- hard stop, overrides everything below
            self._cancel_valve_pulse()
            self.water_valve_close()
            return

        if water_level == 0:  # LOW -- never open the valve (and shut it if it's open)
            self._cancel_valve_pulse()
            self.water_valve_close()
            return

        if self._valve_pulse_active():
            return  # a pulse is in flight; its own timer will close the valve

        # Level 1 (OK) or None: no safety action; fall through to the humidity logic.
                # Level 1 (OK) or None: no safety action; fall through to the humidity logic.
        if self.humidity_min is None:
            return
        if now - self._last_humidity_valve_check_time < self.HUMIDITY_VALVE_COOLDOWN_S:
            return

        current_humidity = self.sensor.get_humidity()
        if current_humidity is not None and current_humidity < self.humidity_min:
            self._last_humidity_valve_check_time = now   # the hour starts only when the valve opens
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
        now = time.time()

        if current_temp is None:
            # No reading: the PID is running blind, so always warn.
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
            "fan=%s vent=%s",
            prefix, current_temp, target, target - current_temp, duty_cycle,
            "ON" if self._exhaust_fan_on else "OFF",
            "OPEN" if self._vent_open else "CLOSED",
        )
        self._last_drive_state = state
        self._last_status_log_time = now

    def regulate_humidity(self, min_humidity, max_humidity):
        # Manual read only; the live limits come from set_humidity_limits() and _update_ventilation().
        current_humidity = self.sensor.get_humidity()
        return current_humidity

    def regulate_co2(self, max_co2):
        # Manual read only; the live limit comes from set_co2_limits() and _update_ventilation().
        current_co2 = self.sensor.get_co2()
        return current_co2


    def start(self):
        """Run regulateTemp() on a background thread every control_interval_s."""
        if self._loop_thread is not None and self._loop_thread.is_alive():
            logger.warning("Control loop already running")
            return

        self._stop_event.clear()
        self._last_loop_progress = time.time()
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
        while not self._stop_event.is_set():
            try:
                self.regulate_temp()
            except Exception:
                logger.exception("Error in temperature control loop")
            self._last_loop_progress = time.time()   # only reached if regulate_temp() came back
            self._stop_event.wait(self.control_interval_s)

    def _watchdog_loop(self):
        """Cuts the Peltier if _run_loop stops making progress (hung sensor read / lock)."""
        while not self._stop_event.wait(self.LOOP_WATCHDOG_CHECK_S):
            stale_s = time.time() - self._last_loop_progress
            if stale_s > self.LOOP_WATCHDOG_STALE_S:
                if not self._watchdog_tripped:
                    self._watchdog_tripped = True
                    logger.error(
                        "Control loop stalled for %.0f s (a sensor read or lock is hung) -- "
                        "cutting the Peltier until it recovers", stale_s,
                    )
                try:
                    self._outputs_off()   # no locks needed; just zeroes both PWM channels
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
        return duty_cycle

    def _drive_cooling(self, output):
        """PID output < 0 -> drive LPWM only, RPWM held at 0%. Returns the applied duty cycle."""
        duty_cycle = self._clamp_duty_cycle(abs(output))
        self.rpwm.ChangeDutyCycle(0)
        self.lpwm.ChangeDutyCycle(duty_cycle)
        return duty_cycle

    def _outputs_off(self):
        """Zero both PWM channels -- no drive in either direction."""
        self.rpwm.ChangeDutyCycle(0)
        self.lpwm.ChangeDutyCycle(0)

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
        self._shutting_down = True  # before stop(): loop must not re-open the vent
        self.stop()
        try:
            self._cancel_valve_pulse()
            self.exhaust_fan_off()
            self.water_valve_close()
            self._force_close_vent()  # fail safe: always close, even if _vent_open thinks it's closed
        except Exception:
            logger.exception("Error turning off fans/water valve/vent")
        try:
            # Stopped last: _force_close_vent() still needs the servo PWM.
            self.rpwm.ChangeDutyCycle(0)
            self.lpwm.ChangeDutyCycle(0)
            self.rpwm.stop()
            self.lpwm.stop()
            self._vent_servo_pwm.stop()
        except Exception:
            logger.exception("Error stopping PWM")
        try:
            # Hard cutoff on top of zeroing duty cycle -- belt and braces.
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