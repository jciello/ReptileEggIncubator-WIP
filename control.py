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

    Fans. The two Peltier heatsink fans are NOT controlled by the Pi at
    all -- no relay, no MOSFET, no GPIO pin. They simply turn on and off
    on their own, outside this code, so nothing here switches or reports
    on them.

    The enclosure exhaust fan is the only plain on/off fan the Pi
    controls. It is switched by a logic-level N-channel MOSFET (IRLZ44N,
    low-side) driven straight from a Pi GPIO, since a GPIO can't source
    enough current for a fan itself. The MOSFET and fan are powered by
    their own 12V 5A adapter, entirely separate from the Pi and from the
    Peltier's own supply rail. It's controlled independently based on
    temperature/humidity/CO2 thresholds (see _update_ventilation()), NOT
    tied to whatever the Peltier happens to be doing at that instant --
    e.g. it can run to vent excess humidity or CO2 even while the
    Peltier itself is idle. It trips whenever temperature, humidity, or
    CO2 goes ABOVE its configured max.

    Exhaust fan MOSFET wiring (low-side switching):
      IRLZ44N Gate   -> GPIO22 (pin 15), through a ~220 ohm series
                        resistor, plus a ~10k pull-down from Gate to GND
                        so the fan stays OFF while the Pi is booting
                        and the pin is still floating.
      IRLZ44N Source -> GND, common with the 12V adapter's GND and the
                        Pi's GND.
      IRLZ44N Drain  -> exhaust fan (-).
      fan (+)        -> 12V adapter (+) (matching your fan's rating).
      A flyback diode across the fan's leads (cathode to fan +) is
      cheap insurance if it's a bare 2-wire DC fan. Drive is plain
      on/off: GPIO HIGH = fan on, LOW = fan off (see
      exhaust_fan_on()/exhaust_fan_off()).

    The only relay in the whole system is the one for the water solenoid
    valve (below).

    Water top-up is handled by a brass electric solenoid valve on the
    reservoir supply line, switched through its own separate single-channel
    relay module (the only relay in the system) -- its own board, its own
    GPIO pin. The valve is assumed to be the usual normally-CLOSED type:
    energizing the coil OPENS it, de-energizing closes it. That makes it
    fail-safe -- a crash, a power loss, or the GPIO release at shutdown all
    leave the line closed. If yours is normally-OPEN (energizing closes it),
    set VALVE_OPEN_WHEN_ENERGIZED = False below.

      NOTE: most cheap opto-isolated relay boards are active-LOW (a LOW
      signal on IN closes/energizes the relay); see RELAY_ACTIVE_LOW
      below if yours isn't.

      VCC  -> Pi 5V   (relay logic/opto side)
      GND  -> Pi GND  (shared reference)
      IN   -> GPIO26 (pin 37) (water solenoid valve -- picked because
                                it's otherwise unused: not I2C, not the
                                DHT22/HC-SR04/IBT-2/relay pins above)

    High-current side: valve supply (match the coil's rating -- 12V DC,
    24V DC, or mains AC) -> relay COM, relay NO -> valve coil -> supply
    return. For a DC coil put a flyback diode across it (cathode to the
    + side) to protect the relay contacts; for mains AC use a relay rated
    for it and keep the wiring properly insulated. Also check the valve's
    minimum operating pressure: pilot-operated (indirect-acting) brass
    valves need some line pressure to open, so on a gravity-fed reservoir
    use a direct-acting valve (rated for 0 bar). A refill holds the valve
    open until the level is back to OK -- see water_valve_open() /
    water_valve_close() and _update_water_valve().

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

    The enclosure vent is driven open/closed by an SG90 micro
    servo. Unlike the DC-motor/L298N setup this replaced, a servo has
    its own internal closed-loop position control (a potentiometer
    feeding its own little control board) -- you command an angle, not
    a run time, and it holds that angle on its own. That's a genuinely
    more reliable way to reach a repeatable position than timing a
    motor, but it comes with a real limitation worth flagging plainly:
    an SG90 is a MICRO servo (~1.8kg.cm / ~25oz.in torque at 4.8V) --
    quite weak. This class still can't verify the vent flap actually
    reached the commanded angle (no external feedback on the vent
    itself, only on the servo's own internal shaft), so if your flap
    has any real resistance -- weight, a spring-loaded catch, binding
    hinges, wind load -- confirm the SG90 can actually move it before
    relying on this in production. A stalled servo won't damage itself
    the way a stalled DC motor might, but it also just won't move the
    vent, silently.

    The vent is controlled off the condition in _update_ventilation():
    OPEN if humidity or CO2 exceed their configured max, CLOSED
    otherwise. The vent is deliberately independent of temperature --
    unlike the exhaust fan above (which does trip on too HOT), the vent
    only responds to humidity/CO2; temperature regulation is left
    entirely to the Peltier.

    SG90 wiring (BCM numbering):
      Vent servo signal -> GPIO20 (physical pin 38)
      (GPIO19, GPIO21 and GPIO25 are free -- a servo only needs one
      signal wire, and there is only one vent now.)
      Servo GND -> Pi GND -- shared reference is required, same as
        every other actuator in this class.
      Servo V+ (red) -> a separate 5V supply, NOT the Pi's own 5V rail.
        An SG90 can draw ~650mA when stalled/starting under load;
        drawing that through the Pi's own 5V rail risks a brownout/
        reset, especially with everything else in this class also
        active. An external 5V supply (1A+), with its GND tied to the
        Pi's GND, is the standard fix. A ~470-1000uF capacitor across
        that 5V supply's rails, close to the servo, is cheap insurance
        against the current spike a servo draws when it starts moving.
      Signal wire (orange/yellow) -> straight to the GPIO pin above. A
        small series resistor (~200-500 ohm) on the signal line is
        common practice for a bit of protection but not strictly
        required.

    Servo position is a standard 50Hz PWM signal, pulse width 0.5-2.5ms
    mapping to 0-180 degrees -- see _servo_angle_to_duty_cycle() for the
    conversion this class uses. VENT_SERVO_CLOSED_ANGLE_DEG and
    VENT_SERVO_OPEN_ANGLE_DEG are tunable to whatever your mechanical
    linkage actually needs; cheap SG90 clones can be inaccurate or bind
    near the very ends of their range, so it's worth keeping both
    angles a little inside 0/180 (say, 10-170) rather than defaulting
    to the extremes.

    There is only ONE physical fan: the enclosure exhaust fan on
    GPIO22 (see wiring above). It also serves as the vent's airflow --
    it runs whenever temperature, humidity or CO2 trips its limit, which
    includes every time the vent is opened for humidity/CO2, so air is
    always being pulled out while the vent is open.
    """

    RPWM_PIN = 12   # GPIO12 (pin 32) -> IBT-2 RPWM (heating direction)
    LPWM_PIN = 13   # GPIO13 (pin 33) -> IBT-2 LPWM (cooling direction)
    R_EN_PIN = 17   # GPIO17 (pin 11) -> IBT-2 R_EN (enable heating side)
    L_EN_PIN = 18   # GPIO18 (pin 12) -> IBT-2 L_EN (enable cooling side)

    # The exhaust fan has its own IRLZ44N gate. The Peltier heatsink fans
    # aren't controlled by the Pi at all, so GPIO5, GPIO6 and GPIO27
    # (pins 29, 31, 13 -- previously relay channels IN1, IN2 and IN4) are
    # now free.
    EXHAUST_FAN_MOSFET_PIN = 22   # GPIO22 (pin 15) -> exhaust fan's IRLZ44N gate (via series resistor)

    WATER_VALVE_PIN = 26  # GPIO26 (pin 37) -> water top-up solenoid valve relay (the only relay left)

    VENT_SERVO_PIN = 20   # GPIO20 (pin 38) -> vent SG90 signal
    # GPIO19, GPIO21 and GPIO25 (pins 35, 40, 22) are free -- a servo
    # only needs one signal wire, and there is only one vent.


    # The exhaust fan is an enclosure fan, controlled independently based
    # on temp/humidity thresholds (see _update_ventilation()) -- it's
    # NOT tied to whether the Peltier happens to be actively driving at
    # that instant. It has its own MOSFET gate (no relay). The Peltier's
    # own heatsink fans aren't controlled by this class.

    # Only the water valve's relay uses this. Flip to False if your
    # relay board is active-HIGH instead (closes the relay on a HIGH
    # signal rather than LOW).
    RELAY_ACTIVE_LOW = True

    # True for the usual normally-CLOSED brass solenoid valve: coil energized
    # = OPEN, de-energized = CLOSED (fail-safe -- see class docstring). Set to
    # False for a normally-OPEN valve (energized = closed).
    VALVE_OPEN_WHEN_ENERGIZED = True

    # RPi.GPIO's PWM is SOFTWARE PWM (a timing loop in a thread). At 25 kHz
    # (40 us period) it can't hold the requested duty cycle -- 90% was measuring
    # as ~57% at the Peltier. ~1 kHz is accurate enough for software PWM, and
    # is fine for a Peltier because heat responds over seconds, not microseconds.
    # For true 25 kHz use hardware PWM (pigpio / dtoverlay pwm-2chan on GPIO12/13).
    PWM_FREQUENCY_HZ = 1000

    MIN_DUTY_CYCLE = 0.0
    # Safety cap while this is still being validated on real hardware --
    # neither PWM channel is allowed above this, no matter what the PID
    # output calls for. Deliberately NOT 100 yet: verify heatsink/fan
    # sizing and thermal behavior at reduced power first, then raise this
    # once you're confident driving the Peltier at full duty won't cook
    # anything. 50% is a reasonable starting ceiling -- tune to taste.
    MAX_DUTY_CYCLE = 90.0

    # Heating boost: while the temperature is more than this many degC BELOW
    # the target, heat at MAX_DUTY_CYCLE (full power) instead of whatever the
    # PID asks for. Once within this band, the PID takes over for the final
    # approach so it doesn't overshoot. Set to None to disable the boost.
    HEAT_BOOST_BAND_C = 0.5

    # Fallback bounds used until set_temperature_limits() is called with the
    # real values from Settings (temp_min/temp_max). Deliberately wide so a
    # forgotten wiring-up doesn't silently clamp someone to a narrow range.
    DEFAULT_TEMP_MIN = 0.0
    DEFAULT_TEMP_MAX = 50.0

    # How often to log a "still alive" status line even when the drive
    # state (idle/heating/cooling) hasn't changed -- state *transitions*
    # are always logged immediately regardless of this.
    STATUS_LOG_INTERVAL_S = 30.0

    # The exhaust fan (MOSFET) is re-evaluated on this cadence rather than
    # every single regulate_temp() cycle. DHT22 reads are slow and not
    # meant to be polled faster than ~1-2s, and app.py's own background
    # loop is already reading the same shared Sensor instance every 5s --
    # checking humidity every control_interval_s (1s by default) on top
    # of that would just make both readers more likely to collide on the
    # same single-wire bus. 5s matches app.py's own poll cadence.
    EXHAUST_CHECK_INTERVAL_S = 5.0

    # No humidity floor/ceiling or CO2 ceiling until set_humidity_limits() /
    # set_co2_limits() are called with real values from Settings --
    # None means the exhaust fan only ever triggers off temp_max, and the
    # water valve's humidity burst logic never fires, until those are
    # wired up.
    DEFAULT_HUMIDITY_MIN = None
    DEFAULT_HUMIDITY_MAX = None
    DEFAULT_CO2_MAX = None

    # Water level (HC-SR04, via sensor.get_water()) is re-evaluated on
    # this cadence for the same reason the exhaust fan is throttled above --
    # avoid hammering a sensor that app.py's own background loop is
    # already polling on the same shared Sensor instance.
    WATER_CHECK_INTERVAL_S = 5.0

    # How long each humidity-triggered valve burst stays open. Short on
    # purpose -- this is a "nudge the reservoir up a bit" pulse, not a
    # fill-to-target action, so a stuck-low humidity reading can't hold
    # the valve open indefinitely and flood things.
    HUMIDITY_VALVE_BURST_S = 2.0   # legacy: no longer used, see WATER_VALVE_PULSE_S

    # How long the valve stays open per pulse, for BOTH the humidity top-up and
    # the low-level refill. The pulse is closed by its own timer (see
    # _pulse_water_valve), NOT by the 1 s control loop, so values under a second
    # are accurate to a few milliseconds. Raise/lower this to change how much
    # water each pulse lets through. Don't go below ~0.1 s: the relay and the
    # solenoid need tens of milliseconds just to move.
    WATER_VALVE_PULSE_S = 0.5

    # How long to wait after a humidity burst closes before checking
    # humidity again and possibly opening another one. Needs to be long
    # enough for the DHT22 reading to settle AND for the added water to
    # actually start raising humidity through evaporation -- both lag
    # well behind the valve itself, so checking too soon just re-triggers
    # on the same stale low reading.
    HUMIDITY_VALVE_COOLDOWN_S = 30.0

    # Servo angle (degrees) for the vent's fully closed / fully open
    # position. The vent swings a full 90 degrees: it closes exactly as
    # far as it opens. CLOSED sits at the servo's 0 degree end (0.5ms
    # pulse) and OPEN at 90. If the SG90 buzzes or strains at CLOSED
    # because the flap hits its stop first, nudge CLOSED up 2-3 degrees
    # (the open travel then shrinks by the same amount unless you raise OPEN too).
    VENT_SERVO_CLOSED_ANGLE_DEG = 0
    VENT_SERVO_OPEN_ANGLE_DEG = 90

    # PWM frequency for servo control. 50Hz (20ms period) is the
    # standard hobby-servo signal rate -- SG90 expects this, not
    # something to tune.
    VENT_SERVO_PWM_FREQUENCY_HZ = 50

    # How long to hold the PWM signal at a new angle before considering
    # the move "done". An SG90 is fast (roughly 0.1s per 60 degrees), so
    # even a full 0-180 sweep finishes well within this; the margin is
    # for whatever mechanical linkage is actually attached, not the
    # servo itself.
    VENT_SERVO_MOVE_TIME_S = 0.8

    # Direction. With the servo viewed from the horn side, angle 0 is the
    # LEFT-most position and angle 90 is a quarter turn to the RIGHT
    # (clockwise). So CLOSED = 0 (left-most, the default/home position) and
    # OPEN = 90 (twists 90 degrees right). If your linkage ends up the
    # other way round, set this True instead of rewiring: it mirrors every
    # angle (0 <-> 180) so "closed" becomes the right-most position.
    VENT_SERVO_REVERSED = False

    # Pulse-width range that maps to 0 and 180 degrees. 0.5-2.5ms is the
    # textbook range, but many SG90s/clones only span ~0.6-2.4ms or
    # 1.0-2.0ms -- outside their real range they stall at the end stop
    # and never reach the angle you asked for (so 'open' and 'close'
    # don't travel the same distance). Calibrate these if the swing isn't
    # a clean 90 degrees.
    VENT_SERVO_MIN_PULSE_MS = 0.5
    VENT_SERVO_MAX_PULSE_MS = 2.5

    # Stop sending PWM once a move finishes. RPi.GPIO's PWM is software
    # timed, so the pulse jitters under CPU load and a servo that keeps
    # receiving it twitches and drifts instead of holding still. The cost
    # is no holding torque while idle -- fine for a light vent flap that
    # sits on its stop; set False if airflow/the linkage pushes it off.
    VENT_SERVO_DETACH_AFTER_MOVE = True

    # How long cleanup() holds the PWM signal at the CLOSED angle before
    # releasing the pin. Longer than a normal move so a weak SG90 pushing
    # against a stiff flap still gets there before the signal disappears.
    VENT_SERVO_SHUTDOWN_HOLD_S = 1.0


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
        # Exhaust fan MOSFET gate: start LOW so the fan can't blip on
        # before exhaust_fan_off() runs below.
        GPIO.setup(self.EXHAUST_FAN_MOSFET_PIN, GPIO.OUT, initial=GPIO.LOW)
        # Water relay: come up in the CLOSED-line state straight away rather
        # than whatever the pin floats to. A bare GPIO.setup() leaves it LOW,
        # which on an active-LOW relay board energizes the coil.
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

        # PWM channel for the vent servo. Started at the CLOSED angle's
        # duty cycle immediately (not 0) -- unlike the fans, "no PWM
        # signal" doesn't mean "off" for a servo, it means "floppy,
        # holding nothing," which would fight the __init__ assumption
        # that the vent starts out manually closed (see class
        # docstring). Actively commanding the closed angle from boot
        # reinforces that assumption instead of leaving it to chance
        # until the first _update_ventilation() call.
        self._vent_servo_pwm = GPIO.PWM(self.VENT_SERVO_PIN, self.VENT_SERVO_PWM_FREQUENCY_HZ)
        self._vent_servo_pwm.start(self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG))
        time.sleep(self.VENT_SERVO_MOVE_TIME_S)  # let it reach the left-most home position
        if self.VENT_SERVO_DETACH_AFTER_MOVE:
            self._vent_servo_pwm.ChangeDutyCycle(0)

        # Both H-bridge halves enabled up front -- direction/power is
        # controlled entirely by which PWM channel is driven (see
        # _drive_heating / _drive_cooling). This is the standard IBT-2
        # wiring pattern; these only get pulled LOW again in cleanup() as
        # a hard cutoff on top of zeroing the duty cycles.
        GPIO.output(self.R_EN_PIN, GPIO.HIGH)
        GPIO.output(self.L_EN_PIN, GPIO.HIGH)

        self._outputs_off()
        self._exhaust_fan_on = False
        self._water_valve_open = False
        self.exhaust_fan_off()
        self.water_valve_close()  # line starts closed
        # The vent is open-loop (no limit-switch feedback) -- this assumes
        # it's already manually positioned fully closed before the
        # script starts, per the class docstring. There's no safe way to
        # "home" it automatically without knowing its real position.
        self._vent_open = False
        # Set at the start of cleanup() so the background loop can't
        # re-open the vent after shutdown has closed it.
        self._shutting_down = False
        self._cleaned_up = False
        self._last_exhaust_check_time = 0.0
        self._last_water_check_time = 0.0
        self._last_water_level = None
        self._humidity_valve_burst_active = False
        self._humidity_valve_burst_started_at = 0.0
        self._last_humidity_valve_check_time = 0.0
        self._last_refill_pulse_time = 0.0
        self._valve_pulse_timer = None
        self._valve_pulse_lock = threading.Lock()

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
        # Output is used directly as Peltier duty cycle in %, so the gains are
        # in %-duty per degC. P=20 -> 1 degC of error = 20% duty. The I term can
        # contribute up to Ki * windup_guard = 0.3 * 100 = 30% duty, enough to
        # hold the setpoint against heat loss. (The old P=2/I=0.1/guard=20 capped
        # total drive at ~5% near the setpoint, so heating stalled short of target.)
        # D is off: the DS18B20 is noisy and it adds nothing here.
        self.pid = PID(P=20.0, I=0.3, D=0.0)
        self.pid.setWindup(100.0)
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
            "max_duty=%.0f%% humidity_min=%s%% humidity_max=%s%% co2_max=%s ppm "
            "vent=CLOSED(assumed)",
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
        the exhaust fan (see _update_ventilation());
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
        Updates the CO2 ceiling used to trigger the exhaust fan
        -- e.g. from the co2_max Settings field. Pass None to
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
            self._log_drive_status("IDLE", 0.0, None, self.target_temperature)
            # The exhaust fan and the water valve don't actually depend on a
            # successful temperature read -- they key off humidity/CO2/
            # water level (both already handle current_temp=None safely).
            # Skipping them here used to mean a dead/disconnected DS18B20
            # silently froze CO2 (and its retry-to-recover logic),
            # humidity-driven venting, and water top-up right along with
            # the temperature control -- three unrelated systems held
            # hostage by one sensor.
            self._update_ventilation(current_temp)
            self._update_water_valve()
            return

        with self._lock:
            target = self.target_temperature
            boosting = (self.HEAT_BOOST_BAND_C is not None
                        and target - current_temp > self.HEAT_BOOST_BAND_C)
            self.pid.update(current_temp)
            if boosting:
                # Anti-windup: the PID's output is ignored while boosting, so
                # don't let its integral term pile up during the long climb
                # (it would saturate and then push the temperature well past
                # the setpoint before unwinding). Holding it at zero hands over
                # to the PID cleanly at the edge of the band, and the integral
                # then builds only from the final approach.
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
        Re-evaluates both airflow responses to temperature/humidity/CO2
        on the same throttled cadence (EXHAUST_CHECK_INTERVAL_S), since
        both need the same humidity/CO2 reads and there's no reason to
        poll the slow DHT22/SCD40 twice for two different actuators:

          - Enclosure exhaust fan (MOSFET) -- independent of
            whatever state the Peltier itself is in. ON if current temperature exceeds temp_max,
            OR current humidity exceeds humidity_max, OR current CO2
            exceeds co2_max (each check only applied when its limit is
            set), OFF otherwise.
          - Vent (SG90 servo, see open_vent()/close_vent()) -- OPEN if
            current humidity exceeds humidity_max, OR current CO2
            exceeds co2_max, CLOSED otherwise. Deliberately not
            temperature-gated at all, unlike the fan above -- see the
            class docstring.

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

        # Logged every time this actually runs (i.e. past the throttle
        # above) so "the vent didn't open/close when I expected" can be
        # checked against what the loop actually saw and decided, rather
        # than guessed at. humidity_max/co2_max showing as None means
        # that check is disabled (never set via Settings) -- a common
        # reason the vent doesn't react to something is a limit that was
        # never actually configured, not a bug in the vent itself. temp
        # is reported here only because it still drives the exhaust
        # fan below -- the vent no longer looks at it at all.
        logger.info(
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

        # The vent responds only to humidity/CO2 -- temperature no longer
        # factors into whether it opens or closes (see class docstring).
        if too_humid or too_much_co2:
            self.open_vent()
        else:
            self.close_vent()

    def _update_water_valve(self):
        """
        Water top-up brass solenoid valve -- one physical valve,
        two independent reasons to open it:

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
        the same reason _update_ventilation() throttles its humidity/CO2
        reads -- avoid hammering sensors that app.py's own background
        loop already polls on the same shared Sensor instance.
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

        if self._valve_pulse_active():
            return  # a pulse is in flight; its own timer will close the valve

        if water_level == 0:  # LOW -- safety refill, independent of humidity
            # One short pulse per water-level read (every WATER_CHECK_INTERVAL_S)
            # until the level climbs back to OK, instead of holding the valve open.
            if now - self._last_refill_pulse_time >= self.WATER_CHECK_INTERVAL_S:
                self._last_refill_pulse_time = now
                self._pulse_water_valve(self.WATER_VALVE_PULSE_S)
            return

        # water_level is 1 (OK) or None (no reading): no safety refill
        # needed/possible right now -- fall through to the humidity logic,
        # which uses the same valve.
        if self.humidity_min is None:
            return
        if now - self._last_humidity_valve_check_time < self.HUMIDITY_VALVE_COOLDOWN_S:
            return
        self._last_humidity_valve_check_time = now

        current_humidity = self.sensor.get_humidity()
        if current_humidity is not None and current_humidity < self.humidity_min:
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
            "fan=%s vent=%s",
            prefix, current_temp, target, target - current_temp, duty_cycle,
            "ON" if self._exhaust_fan_on else "OFF",
            "OPEN" if self._vent_open else "CLOSED",
        )
        self._last_drive_state = state
        self._last_status_log_time = now

    def regulate_humidity(self, min_humidity, max_humidity):
        # The exhaust fan (MOSFET) is now actually wired up -- see
        # _update_ventilation(), called automatically from
        # regulate_temp() on every control loop tick. This method is
        # kept as a simple manual/external read; set_humidity_limits()
        # is what actually feeds the live threshold.
        current_humidity = self.sensor.get_humidity()
        return current_humidity

    def regulate_co2(self, max_co2):
        # Also wired into the exhaust fan (MOSFET) now -- see
        # _update_ventilation(), called automatically from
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
        Drives a relay coil -- currently only the water valve's relay
        (the fans are MOSFET-driven and don't use this). energized=True
        energizes the coil (switches COM from NC to NO); False
        de-energizes it (COM rests on NC). Respects RELAY_ACTIVE_LOW so
        this behaves correctly regardless of which polarity your
        specific relay board expects.
        """
        if self.RELAY_ACTIVE_LOW:
            GPIO.output(pin, GPIO.LOW if energized else GPIO.HIGH)
        else:
            GPIO.output(pin, GPIO.HIGH if energized else GPIO.LOW)

    def exhaust_fan_on(self):
        """
        Turns the enclosure exhaust fan on by driving its IRLZ44N gate
        HIGH. This is a MOSFET, not a relay, so it does NOT go through
        _set_relay()/RELAY_ACTIVE_LOW -- HIGH is always "on" here.
        """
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
        """
        Converts a servo angle (0-180 degrees) to the PWM duty cycle
        percentage that produces it, using the pulse range set by
        VENT_SERVO_MIN/MAX_PULSE_MS (standard hobby-servo convention).
        """
        angle_deg = max(0, min(180, angle_deg))
        if self.VENT_SERVO_REVERSED:
            angle_deg = 180 - angle_deg
        span_ms = self.VENT_SERVO_MAX_PULSE_MS - self.VENT_SERVO_MIN_PULSE_MS
        pulse_ms = self.VENT_SERVO_MIN_PULSE_MS + (angle_deg / 180.0) * span_ms
        period_ms = 1000.0 / self.VENT_SERVO_PWM_FREQUENCY_HZ
        return (pulse_ms / period_ms) * 100.0

    def _move_vent_servo(self, angle_deg, hold_s):
        """
        Single place that actually moves the servo: send the angle's
        pulse, wait hold_s for it to arrive, then (optionally) stop the
        signal so the servo doesn't jitter while idle.
        """
        duty = self._servo_angle_to_duty_cycle(angle_deg)
        self._vent_servo_pwm.ChangeDutyCycle(duty)
        time.sleep(hold_s)
        if self.VENT_SERVO_DETACH_AFTER_MOVE:
            self._vent_servo_pwm.ChangeDutyCycle(0)

    def open_vent(self):
        """
        Opens the vent by commanding its servo to VENT_SERVO_OPEN_ANGLE_DEG.
        (The single exhaust fan is controlled separately by
        _update_ventilation().) No-op if the vent is
        already open -- a servo holding its current angle costs nothing
        to re-command, but skipping the redundant call (and its
        VENT_SERVO_MOVE_TIME_S wait) avoids blocking the control loop
        for no reason.
        """
        if self._vent_open or self._shutting_down:
            return
        logger.info("Vent OPENING")
        target_duty_cycle = self._servo_angle_to_duty_cycle(self.VENT_SERVO_OPEN_ANGLE_DEG)
        # Logged so a servo that still doesn't move can be told apart
        # from this code path never being reached at all -- if this line
        # shows up but nothing physically moves, the problem is
        # downstream of Python (signal quality, power, or mechanical
        # load), not the control logic.
        logger.info(
            "Vent: commanding servo on pin %s to OPEN angle=%d deg (duty=%.2f%%)",
            self.VENT_SERVO_PIN, self.VENT_SERVO_OPEN_ANGLE_DEG, target_duty_cycle,
        )
        self._move_vent_servo(self.VENT_SERVO_OPEN_ANGLE_DEG, self.VENT_SERVO_MOVE_TIME_S)
        self._vent_open = True
        logger.info("Vent OPEN")

    def close_vent(self):
        """
        Closes the vent by commanding its servo to
        VENT_SERVO_CLOSED_ANGLE_DEG -- see open_vent() for why this is
        a no-op if already closed.
        """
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
        Shutdown-only close. Unlike close_vent(), this ignores the
        _vent_open flag (which is just an assumption -- the vent is
        open-loop) and always commands the CLOSED angle, then holds it
        VENT_SERVO_SHUTDOWN_HOLD_S so the SG90 actually gets there before
        the PWM signal is torn down.
        """
        try:
            duty = self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG)
            logger.info("Shutdown: forcing vent servo to CLOSED (duty=%.2f%%)", duty)
            self._move_vent_servo(self.VENT_SERVO_CLOSED_ANGLE_DEG, self.VENT_SERVO_SHUTDOWN_HOLD_S)
            self._vent_open = False
        except Exception:
            logger.exception("Error force-closing vent on shutdown")

    def water_valve_open(self):
        """
        Opens the water top-up line. For a normally-closed valve (the
        default) that means energizing the relay coil.
        """
        if not self._water_valve_open:
            logger.info("Water valve OPEN")
        self._set_relay(self.WATER_VALVE_PIN, self.VALVE_OPEN_WHEN_ENERGIZED)
        self._water_valve_open = True

    def water_valve_close(self):
        """
        Closes the water top-up line. For a normally-closed valve (the
        default) that means de-energizing the relay coil, which is also the
        state it falls back to if the program dies or the GPIO is released.
        """
        if self._water_valve_open:
            logger.info("Water valve CLOSED")
        self._set_relay(self.WATER_VALVE_PIN, not self.VALVE_OPEN_WHEN_ENERGIZED)
        self._water_valve_open = False

    # --- Lifecycle -------------------------------------------------------------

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
            self.water_valve_close()  # fail safe: close the line (a normally-closed valve also stays closed when the GPIO is released right after)
            self._force_close_vent()  # fail safe: always close, even if _vent_open thinks it's closed
        except Exception:
            logger.exception("Error turning off fans/water valve/vent")
        try:
            # Stopped only after the shutdown calls above, since
            # _force_close_vent() still needs the live servo PWM
            # channel to actually command anything through.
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