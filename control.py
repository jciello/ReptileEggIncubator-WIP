import logging
import threading
import time

import RPi.GPIO as GPIO

from sensor import Sensor
from PID import PID  # local PID controller: exposes SetPoint, update(feedback), output

logger = logging.getLogger(__name__)


class Control:
    """
    Drives the Peltier through an IBT-2 (BTS7960-based) dual H-bridge motor
    driver module instead of a pair of SPDT relays. The IBT-2 gives us two
    independent PWM inputs -- RPWM and LPWM -- one per direction, plus a
    R_EN/L_EN enable pin for each half-bridge:

      - Driving RPWM with PWM (LPWM at 0%)  -> current one way  -> heating
      - Driving LPWM with PWM (RPWM at 0%)  -> current the other way -> cooling
      - R_EN/L_EN are left HIGH the whole time during normal operation
        (that's the standard IBT-2 wiring pattern); cleanup() pulls them
        LOW as a hard cutoff on top of zeroing the PWM duty cycles.

    IBT-2 wiring (BCM numbering):
      RPWM -> GPIO12 (physical pin 32)
      LPWM -> GPIO13 (physical pin 33)
      R_EN -> GPIO17 (physical pin 11)
      L_EN -> GPIO18 (physical pin 12)
      VCC  -> Pi 5V (logic supply for the IBT-2 board itself)
      GND  -> Pi GND (shared ground)
      B+/B- -> Peltier supply rail (separate, higher-current PSU)
      M+/M- -> Peltier terminals

    Four fans are switched through a 4-relay module (all 4 channels
    used) rather than driven from the Pi directly, since the Pi's GPIOs
    can't source enough current for fans. The relays are powered by
    their own 12V 5A adapter -- entirely separate from the Pi and from
    the Peltier's own supply rail.

    The 4 fans split into two independently-controlled groups:
      - IN1/IN2: mounted on the Peltier's own heatsinks. Mirror its
        drive state -- on whenever it's actively heating or cooling,
        off when idle (see regulate_temp()).
      - IN3/IN4: enclosure exhaust fans. Controlled independently based
        on temperature/humidity/CO2 thresholds (see
        _update_exhaust_fans()), NOT tied to whatever the Peltier
        happens to be doing at that instant -- e.g. they can run to
        vent excess humidity or CO2 even while the Peltier itself is
        idle. They trip whenever temperature, humidity, or CO2 goes
        ABOVE its configured max.

    4-relay module wiring (BCM numbering):
      VCC  -> Pi 5V           (logic side -- powers the relay coils/optos)
      GND  -> Pi GND          (shared reference; required for INx to work)
      IN1  -> GPIO5  (pin 29) (Peltier fan 1)
      IN2  -> GPIO6  (pin 31) (Peltier fan 2)
      IN3  -> GPIO22 (pin 15) (exhaust fan 1)
      IN4  -> GPIO27 (pin 13) (exhaust fan 2)

    High-current side, per fan channel:
      12V adapter (+) -> relay COM
      relay NC        -> fan (+)   (NC, not NO -- fans are powered when
                                     the relay is DE-energized; energizing
                                     it breaks the connection and cuts
                                     fan power. See peltier_fans_on()/
                                     peltier_fans_off()/exhaust_fans_on()/
                                     exhaust_fans_off().)
      fan (-)         -> 12V adapter GND (common return, shared by all 4 fans)

    Most cheap opto-isolated relay boards are active-LOW (a LOW signal on
    INx closes/energizes that relay); see RELAY_ACTIVE_LOW below if yours
    isn't.

    Water top-up is handled by a single normally-closed solenoid valve on
    the reservoir supply line, switched through its own separate
    single-channel relay module -- its own board, its own GPIO pin, not
    one of the 4 channels on the fan relay module above:

      VCC  -> Pi 5V   (relay logic/opto side)
      GND  -> Pi GND  (shared reference)
      IN   -> GPIO26 (pin 37) (water solenoid valve -- picked because it's
                                otherwise unused: not I2C, not the DHT22/
                                HC-SR04/IBT-2/relay pins above)

    High-current side: 12V supply -> relay COM -> valve coil -> 12V
    supply GND. Solenoid coils are inductive loads -- make sure the
    valve or relay board has a flyback diode across the coil, or add
    one yourself, to protect the relay contacts from the switching
    spike. The valve is normally-closed (no flow when de-energized), so
    energizing the relay opens it and lets water flow into the
    reservoir -- see water_valve_open()/water_valve_close() and
    _update_water_valve(). Same RELAY_ACTIVE_LOW polarity assumption as
    the fan relays applies here too.

    The same valve serves two independent jobs, both handled in
    _update_water_valve():
      - Reservoir safety refill: water level (HC-SR04) reads LOW ->
        valve opens and stays open until the reservoir is back to OK or
        FULL. This runs regardless of humidity -- an empty reservoir has
        nothing left to evaporate from.
      - Humidity floor: humidity_min is the real trigger for "is there
        enough moisture in the air" -- when current humidity drops below
        it, the valve opens in a short HUMIDITY_VALVE_BURST_S burst (to
        top up the reservoir a bit, giving it more surface area to
        evaporate from) rather than staying open, since neither the
        DHT22 reading nor the resulting evaporation react instantly --
        holding the valve open until humidity_min is satisfied would
        badly overshoot. After a burst it waits HUMIDITY_VALVE_COOLDOWN_S
        before re-checking humidity and possibly opening again.
      Either job is skipped once the reservoir reads FULL, so neither
      one can overflow it.
    """

    RPWM_PIN = 12   # GPIO12 (pin 32) -> IBT-2 RPWM (heating direction)
    LPWM_PIN = 13   # GPIO13 (pin 33) -> IBT-2 LPWM (cooling direction)
    R_EN_PIN = 17   # GPIO17 (pin 11) -> IBT-2 R_EN (enable heating side)
    L_EN_PIN = 18   # GPIO18 (pin 12) -> IBT-2 L_EN (enable cooling side)

    FAN1_RELAY_PIN = 5    # GPIO5  (pin 29) -> 4-relay module IN1 (Peltier fan 1)
    FAN2_RELAY_PIN = 6    # GPIO6  (pin 31) -> 4-relay module IN2 (Peltier fan 2)
    FAN3_RELAY_PIN = 22   # GPIO22 (pin 15) -> 4-relay module IN3 (exhaust fan 1)
    FAN4_RELAY_PIN = 27   # GPIO27 (pin 13) -> 4-relay module IN4 (exhaust fan 2)

    WATER_VALVE_PIN = 26  # GPIO26 (pin 37) -> water top-up solenoid valve relay

    # IN1/IN2 sit on the Peltier's own heatsinks and mirror its drive
    # state (see regulate_temp()). IN3/IN4 are enclosure exhaust fans,
    # controlled independently based on temp/humidity thresholds (see
    # _update_exhaust_fans()) -- they're NOT tied to whether the Peltier
    # happens to be actively driving at that instant.
    PELTIER_FAN_PINS = (FAN1_RELAY_PIN, FAN2_RELAY_PIN)
    EXHAUST_FAN_PINS = (FAN3_RELAY_PIN, FAN4_RELAY_PIN)
    FAN_RELAY_PINS = PELTIER_FAN_PINS + EXHAUST_FAN_PINS  # all 4, for setup/cleanup

    # Flip to False if your specific relay board is active-HIGH instead
    # (closes the relay on a HIGH signal rather than LOW).
    RELAY_ACTIVE_LOW = True

    PWM_FREQUENCY_HZ = 25000  # 25 kHz is a common Peltier drive frequency

    MIN_DUTY_CYCLE = 0.0
    # Safety cap while this is still being validated on real hardware --
    # neither PWM channel is allowed above this, no matter what the PID
    # output calls for. Deliberately NOT 100 yet: verify heatsink/fan
    # sizing and thermal behavior at reduced power first, then raise this
    # once you're confident driving the Peltier at full duty won't cook
    # anything. 50% is a reasonable starting ceiling -- tune to taste.
    MAX_DUTY_CYCLE = 50.0

    # Fallback bounds used until set_temperature_limits() is called with the
    # real values from Settings (temp_min/temp_max). Deliberately wide so a
    # forgotten wiring-up doesn't silently clamp someone to a narrow range.
    DEFAULT_TEMP_MIN = 0.0
    DEFAULT_TEMP_MAX = 50.0

    # How often to log a "still alive" status line even when the drive
    # state (idle/heating/cooling) hasn't changed -- state *transitions*
    # are always logged immediately regardless of this.
    STATUS_LOG_INTERVAL_S = 30.0

    # Exhaust fans (IN3/IN4) are re-evaluated on this cadence rather than
    # every single regulate_temp() cycle. DHT22 reads are slow and not
    # meant to be polled faster than ~1-2s, and app.py's own background
    # loop is already reading the same shared Sensor instance every 5s --
    # checking humidity every control_interval_s (1s by default) on top
    # of that would just make both readers more likely to collide on the
    # same single-wire bus. 5s matches app.py's own poll cadence.
    EXHAUST_CHECK_INTERVAL_S = 5.0

    # No humidity floor/ceiling or CO2 ceiling until set_humidity_limits() /
    # set_co2_limits() are called with real values from Settings --
    # None means exhaust fans only ever trigger off temp_max, and the
    # water valve's humidity burst logic never fires, until those are
    # wired up.
    DEFAULT_HUMIDITY_MIN = None
    DEFAULT_HUMIDITY_MAX = None
    DEFAULT_CO2_MAX = None

    # Water level (HC-SR04, via sensor.get_water()) is re-evaluated on
    # this cadence for the same reason exhaust fans are throttled above --
    # avoid hammering a sensor that app.py's own background loop is
    # already polling on the same shared Sensor instance.
    WATER_CHECK_INTERVAL_S = 5.0

    # How long each humidity-triggered valve burst stays open. Short on
    # purpose -- this is a "nudge the reservoir up a bit" pulse, not a
    # fill-to-target action, so a stuck-low humidity reading can't hold
    # the valve open indefinitely and flood things.
    HUMIDITY_VALVE_BURST_S = 2.0

    # How long to wait after a humidity burst closes before checking
    # humidity again and possibly opening another one. Needs to be long
    # enough for the DHT22 reading to settle AND for the added water to
    # actually start raising humidity through evaporation -- both lag
    # well behind the valve itself, so checking too soon just re-triggers
    # on the same stale low reading.
    HUMIDITY_VALVE_COOLDOWN_S = 30.0

    def __init__(self, target_temperature=22.0, control_interval_s=1.0,
                 temp_min=DEFAULT_TEMP_MIN, temp_max=DEFAULT_TEMP_MAX,
                 humidity_min=DEFAULT_HUMIDITY_MIN, humidity_max=DEFAULT_HUMIDITY_MAX,
                 co2_max=DEFAULT_CO2_MAX, sensor=None):
        """
        sensor: an existing Sensor instance to reuse (e.g. the one app.py
        already created for env/heartbeat polling). If omitted, Control
        creates its own -- fine for standalone use, but do NOT do this
        alongside app.py, since Sensor.__init__ sets up its own DHT22
        pin, I2C bus, and heartbeat threads; two separate instances would
        fight over the same physical hardware.
        """
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        GPIO.setup(self.RPWM_PIN, GPIO.OUT)
        GPIO.setup(self.LPWM_PIN, GPIO.OUT)
        GPIO.setup(self.R_EN_PIN, GPIO.OUT)
        GPIO.setup(self.L_EN_PIN, GPIO.OUT)
        for pin in self.FAN_RELAY_PINS:
            GPIO.setup(pin, GPIO.OUT)
        GPIO.setup(self.WATER_VALVE_PIN, GPIO.OUT)

        self.rpwm = GPIO.PWM(self.RPWM_PIN, self.PWM_FREQUENCY_HZ)
        self.lpwm = GPIO.PWM(self.LPWM_PIN, self.PWM_FREQUENCY_HZ)
        self.rpwm.start(0)
        self.lpwm.start(0)

        # Both H-bridge halves enabled up front -- direction/power is
        # controlled entirely by which PWM channel is driven (see
        # _drive_heating / _drive_cooling). This is the standard IBT-2
        # wiring pattern; these only get pulled LOW again in cleanup() as
        # a hard cutoff on top of zeroing the duty cycles.
        GPIO.output(self.R_EN_PIN, GPIO.HIGH)
        GPIO.output(self.L_EN_PIN, GPIO.HIGH)

        self._outputs_off()
        self._peltier_fans_on = False
        self._exhaust_fans_on = False
        self._water_valve_open = False
        self.peltier_fans_off()  # both relays start de-energized (fans off, per NC wiring)
        self.exhaust_fans_off()
        self.water_valve_close()  # valve starts de-energized (closed, per NC wiring)
        self._last_exhaust_check_time = 0.0
        self._last_water_check_time = 0.0
        self._last_water_level = None
        self._humidity_valve_burst_active = False
        self._humidity_valve_burst_started_at = 0.0
        self._last_humidity_valve_check_time = 0.0

        # Only clean up the sensor in cleanup() if Control created it
        # itself -- if it was handed a shared instance, whoever created
        # that instance (e.g. app.py) owns its lifecycle.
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

        # Tune P, I, D to your physical setup.
        self.pid = PID(P=2.0, I=0.1, D=0.05)
        self.pid.SetPoint = self.target_temperature

        self.control_interval_s = control_interval_s
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._loop_thread = None

        # Tracks the last logged drive state ("IDLE"/"HEATING"/"COOLING")
        # and when we last emitted a status line, so regulate_temp() can
        # log immediately on any change plus a periodic snapshot
        # otherwise -- see _log_drive_status().
        self._last_drive_state = "IDLE"
        self._last_status_log_time = 0.0

        logger.info(
            "Peltier control initialized: target=%.1fC range=[%.1f, %.1f]C "
            "max_duty=%.0f%% humidity_min=%s%% humidity_max=%s%% co2_max=%s ppm",
            self.target_temperature, self.temp_min, self.temp_max,
            self.MAX_DUTY_CYCLE, self.humidity_min, self.humidity_max, self.co2_max,
        )

    # --- Public control API -------------------------------------------------

    def change_temp(self, new_temp):
        """
        Updates the target temperature, clamped to [temp_min, temp_max].
        Returns the value actually applied (which may differ from
        new_temp if it was out of range) so the caller can reflect the
        clamped value back to wherever it came from (e.g. Settings).
        """
        with self._lock:
            clamped = min(max(new_temp, self.temp_min), self.temp_max)
            self.target_temperature = clamped
            self.pid.SetPoint = clamped
            return clamped

    def set_temperature_limits(self, temp_min, temp_max):
        """
        Updates the allowed setpoint range (e.g. from the temp_min/temp_max
        Settings fields). If the current target temperature falls outside
        the new bounds, it's pulled back into range immediately so the
        incubator never keeps trying to maintain a temperature that's no
        longer considered safe/valid for the current settings. Returns the
        (possibly re-clamped) target temperature.
        """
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
        Updates the allowed humidity range -- e.g. from the
        humidity_min/humidity_max Settings fields. humidity_max drives
        the exhaust fans (IN3/IN4, see _update_exhaust_fans());
        humidity_min drives the water valve's humidity-burst logic (see
        _update_water_valve()) -- dropping below it means the air's too
        dry, and the fix is adding water for evaporation, not venting.
        Pass None for either bound to disable that side of the check.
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
        """
        Updates the CO2 ceiling used to trigger the exhaust fans
        (IN3/IN4) -- e.g. from the co2_max Settings field. Pass None to
        disable CO2-based exhaust triggering entirely.
        """
        with self._lock:
            self.co2_max = co2_max

    def regulate_temp(self):
        """
        Reads the current temperature, updates the PID controller, and drives
        the IBT-2's RPWM/LPWM channels accordingly. Safe to call directly
        (e.g. from your own loop) or let start()/stop() run it for you.

        Also logs whether the Peltier is actually idle, heating, or
        cooling (with duty cycle + temperature error) so you can confirm
        from the logs alone that it's working and which direction it's
        driving, without needing to watch it run live.
        """
        current_temp = self.sensor.get_temperature()

        if current_temp is None:
            # sensor.get_temperature() returns None on a failed read (no
            # DS18B20 found, bad checksum, etc). PID.update() has no
            # None-guard of its own -- self.SetPoint - None raises
            # TypeError immediately, which would otherwise bubble up,
            # get caught by _run_loop()'s try/except, and skip this
            # entire cycle silently. That left the Peltier AND the fans
            # frozen at whatever they were doing on the last successful
            # read -- including a stale "Fans ON" log that never updated
            # again even though nothing was actually being driven anymore.
            # Fail safe instead: everything off, and say so loudly.
            self._outputs_off()
            self.peltier_fans_off()
            self._log_drive_status("IDLE", 0.0, None, self.target_temperature)
            # Exhaust fans and the water valve don't actually depend on a
            # successful temperature read -- they key off humidity/CO2/
            # water level (both already handle current_temp=None safely).
            # Skipping them here used to mean a dead/disconnected DS18B20
            # silently froze CO2 (and its retry-to-recover logic),
            # humidity-driven venting, and water top-up right along with
            # the temperature control -- three unrelated systems held
            # hostage by one sensor.
            self._update_exhaust_fans(current_temp)
            self._update_water_valve()
            return

        with self._lock:
            self.pid.update(current_temp)
            output = self.pid.output
            target = self.target_temperature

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

        # Peltier heatsink fans (IN1/IN2) mirror its own drive state --
        # on for as long as it's actively heating or cooling, off when
        # idle. If you'd rather they run continuously regardless of
        # Peltier state, call peltier_fans_on() once from start() instead
        # and drop this.
        if state == "IDLE":
            self.peltier_fans_off()
        else:
            self.peltier_fans_on()

        self._update_exhaust_fans(current_temp)
        self._update_water_valve()
        self._log_drive_status(state, duty_cycle, current_temp, target)

    def _update_exhaust_fans(self, current_temp):
        """
        Enclosure exhaust fans (IN3/IN4) -- independent of the Peltier
        heatsink fans and of whatever state the Peltier itself is in.
        Turns them on if current temperature exceeds temp_max, OR
        current humidity exceeds humidity_max, OR current CO2 exceeds
        co2_max (each check only applied when its limit is set), off
        otherwise.

        Throttled to EXHAUST_CHECK_INTERVAL_S rather than running every
        regulate_temp() cycle, since it needs humidity/CO2 readings and
        the DHT22 in particular is slow, shared with app.py's own
        background poll on the same Sensor instance, and not meant to
        be hammered every second.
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

        if too_hot or too_humid or too_much_co2:
            self.exhaust_fans_on()
        else:
            self.exhaust_fans_off()

    def _update_water_valve(self):
        """
        Water top-up solenoid valve -- one physical valve, two
        independent reasons to open it:

          1. Reservoir safety refill: water level (HC-SR04, via
             sensor.get_water()) reads LOW (0) -> open and stay open
             until back to OK (1) or FULL (2). Runs regardless of
             humidity -- an empty reservoir has nothing left to
             evaporate from, so this always wins.
          2. Humidity floor: humidity_min is what actually says "the air
             is too dry" -- when current humidity reads below it, open
             the valve for a short HUMIDITY_VALVE_BURST_S burst (topping
             up the reservoir a bit gives it more surface area to
             evaporate from), then close and wait
             HUMIDITY_VALVE_COOLDOWN_S before checking humidity again.
             Bursting instead of holding the valve open matters here --
             neither the DHT22 reading nor the resulting evaporation
             react anywhere near instantly, so leaving it open until
             humidity_min is satisfied would badly overshoot.

        Either path is skipped once the reservoir reads FULL, so neither
        one can overflow it. A None water reading (sensor not wired up /
        out of range / timing glitch) is treated like OK -- left alone
        rather than guessing -- which still lets the humidity-burst path
        run underneath it.

        Throttled to WATER_CHECK_INTERVAL_S for the water-level read, for
        the same reason _update_exhaust_fans() throttles its humidity/CO2
        reads -- avoid hammering sensors that app.py's own background
        loop already polls on the same shared Sensor instance.
        """
        now = time.time()

        if now - self._last_water_check_time >= self.WATER_CHECK_INTERVAL_S:
            self._last_water_check_time = now
            self._last_water_level = self.sensor.get_water()
        water_level = self._last_water_level

        if water_level == 2:  # FULL -- hard stop, overrides everything below
            self.water_valve_close()
            self._humidity_valve_burst_active = False
            return

        if water_level == 0:  # LOW -- safety refill, independent of humidity
            self.water_valve_open()
            self._humidity_valve_burst_active = False
            return

        # water_level is 1 (OK) or None (no reading): no safety refill
        # needed/possible right now -- fall through to the humidity-burst
        # logic below, which uses the same valve.

        if self._humidity_valve_burst_active:
            if now - self._humidity_valve_burst_started_at >= self.HUMIDITY_VALVE_BURST_S:
                self.water_valve_close()
                self._humidity_valve_burst_active = False
                self._last_humidity_valve_check_time = now
            return

        if self.humidity_min is None:
            return
        if now - self._last_humidity_valve_check_time < self.HUMIDITY_VALVE_COOLDOWN_S:
            return
        self._last_humidity_valve_check_time = now

        current_humidity = self.sensor.get_humidity()
        if current_humidity is not None and current_humidity < self.humidity_min:
            self.water_valve_open()
            self._humidity_valve_burst_active = True
            self._humidity_valve_burst_started_at = now

    def _log_drive_status(self, state, duty_cycle, current_temp, target):
        """
        Logs an immediate line the moment the drive state changes
        (idle <-> heating <-> cooling), and otherwise a periodic "still
        alive" snapshot every STATUS_LOG_INTERVAL_S even with no change --
        so a silent log doesn't get mistaken for a dead control loop.
        """
        now = time.time()

        if current_temp is None:
            # No real temperature reading -- the PID is running blind.
            # Worth flagging loudly regardless of the throttle, since this
            # means nothing it's doing right now is actually meaningful.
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
            "peltier_fans=%s exhaust_fans=%s",
            prefix, current_temp, target, target - current_temp, duty_cycle,
            "ON" if self._peltier_fans_on else "OFF",
            "ON" if self._exhaust_fans_on else "OFF",
        )
        self._last_drive_state = state
        self._last_status_log_time = now

    def regulate_humidity(self, min_humidity, max_humidity):
        # The exhaust fans (IN3/IN4) are now actually wired up -- see
        # _update_exhaust_fans(), called automatically from
        # regulate_temp() on every control loop tick. This method is
        # kept as a simple manual/external read; set_humidity_limits()
        # is what actually feeds the live threshold.
        current_humidity = self.sensor.get_humidity()
        return current_humidity

    def regulate_co2(self, max_co2):
        # Also wired into the exhaust fans (IN3/IN4) now -- see
        # _update_exhaust_fans(), called automatically from
        # regulate_temp() on every control loop tick. This method is
        # kept as a simple manual/external read; set_co2_limits() is
        # what actually feeds the live threshold.
        current_co2 = self.sensor.get_co2()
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
        logger.info(
            "Peltier control loop started (interval=%.1fs)", self.control_interval_s
        )

    def stop(self):
        """Signal the background loop to stop and wait for it to exit."""
        self._stop_event.set()
        if self._loop_thread is not None:
            self._loop_thread.join(timeout=self.control_interval_s * 2)
        logger.info("Peltier control loop stopped")

    def _run_loop(self):
        while not self._stop_event.is_set():
            try:
                self.regulate_temp()
            except Exception:
                logger.exception("Error in temperature control loop")
            self._stop_event.wait(self.control_interval_s)

    # --- Internal helpers ----------------------------------------------------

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
        """
        Drives one channel of the 4-relay module's coil. energized=True
        energizes the coil (switches COM from NC to NO); False
        de-energizes it (COM rests on NC). This is purely about the
        relay's electrical state -- whether that means a given fan is on
        or off depends on which terminal (NO or NC) it's wired to; see
        fans_on()/fans_off(). Respects RELAY_ACTIVE_LOW so this behaves
        correctly regardless of which polarity your specific relay board
        expects.
        """
        if self.RELAY_ACTIVE_LOW:
            GPIO.output(pin, GPIO.LOW if energized else GPIO.HIGH)
        else:
            GPIO.output(pin, GPIO.HIGH if energized else GPIO.LOW)

    def peltier_fans_on(self):
        """
        Turns the Peltier's heatsink fans (IN1/IN2) on. Fans are wired to
        each relay's NC (normally closed) terminal, so they're powered
        when the relay coil is de-energized -- this OPENS both relay
        channels, not closes them.
        """
        if not self._peltier_fans_on:
            logger.info("Peltier fans ON")
        for pin in self.PELTIER_FAN_PINS:
            self._set_relay(pin, False)  # de-energize -> NC contact makes -> fan powered
        self._peltier_fans_on = True

    def peltier_fans_off(self):
        """
        Turns the Peltier's heatsink fans (IN1/IN2) off. Energizing the
        relay breaks the NC contact, cutting fan power -- this CLOSES
        both relay channels.
        """
        if self._peltier_fans_on:
            logger.info("Peltier fans OFF")
        for pin in self.PELTIER_FAN_PINS:
            self._set_relay(pin, True)  # energize -> NC contact breaks -> fan off
        self._peltier_fans_on = False

    def exhaust_fans_on(self):
        """
        Turns the enclosure exhaust fans (IN3/IN4) on. Same NC wiring as
        the Peltier fans -- de-energizing opens the relay and powers
        the fan.
        """
        if not self._exhaust_fans_on:
            logger.info("Exhaust fans ON")
        for pin in self.EXHAUST_FAN_PINS:
            self._set_relay(pin, False)
        self._exhaust_fans_on = True

    def exhaust_fans_off(self):
        """Turns the enclosure exhaust fans (IN3/IN4) off."""
        if self._exhaust_fans_on:
            logger.info("Exhaust fans OFF")
        for pin in self.EXHAUST_FAN_PINS:
            self._set_relay(pin, True)
        self._exhaust_fans_on = False

    def water_valve_open(self):
        """
        Opens the water top-up solenoid valve. The valve is
        normally-closed, so it takes an energized relay coil to let
        water flow -- opposite of the fan relays, which power their
        (NC-wired) load when DE-energized.
        """
        if not self._water_valve_open:
            logger.info("Water valve OPEN")
        self._set_relay(self.WATER_VALVE_PIN, True)  # energize -> valve opens
        self._water_valve_open = True

    def water_valve_close(self):
        """Closes the water top-up solenoid valve (relay de-energized)."""
        if self._water_valve_open:
            logger.info("Water valve CLOSED")
        self._set_relay(self.WATER_VALVE_PIN, False)  # de-energize -> valve closes
        self._water_valve_open = False

    # --- Lifecycle -------------------------------------------------------------

    def cleanup(self):
        """Stop the loop, kill both PWM channels, disable the H-bridge, turn off the fans, and release GPIO + sensors."""
        self.stop()
        try:
            self.rpwm.ChangeDutyCycle(0)
            self.lpwm.ChangeDutyCycle(0)
            self.rpwm.stop()
            self.lpwm.stop()
        except Exception:
            logger.exception("Error stopping PWM")
        try:
            # Hard cutoff on top of zeroing duty cycle -- belt and braces.
            GPIO.output(self.R_EN_PIN, GPIO.LOW)
            GPIO.output(self.L_EN_PIN, GPIO.LOW)
        except Exception:
            logger.exception("Error disabling IBT-2 enable pins")
        try:
            self.peltier_fans_off()
            self.exhaust_fans_off()
            self.water_valve_close()  # fail safe: don't leave the reservoir filling unattended
        except Exception:
            logger.exception("Error turning off fans/water valve")
        if self._owns_sensor:
            try:
                self.sensor.cleanup()
            except Exception:
                logger.exception("Error cleaning up sensor")
        GPIO.cleanup([
            self.RPWM_PIN, self.LPWM_PIN, self.R_EN_PIN, self.L_EN_PIN,
            *self.FAN_RELAY_PINS, self.WATER_VALVE_PIN,
        ])

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.cleanup()