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

    Four fans in two groups. The two Peltier heatsink fans are switched
    through channels IN1/IN2 of a 4-relay module (IN3/IN4 are now unused
    and free), and the two enclosure exhaust fans share ONE logic-level
    N-channel MOSFET (IRLZ44N) driven straight from a Pi GPIO -- neither
    is driven from the Pi's pins directly since a GPIO can't source
    enough current for fans. The relays and fans are powered by their
    own 12V 5A adapter -- entirely separate from the Pi and from the
    Peltier's own supply rail.

    The 4 fans split into two independently-controlled groups:
      - IN1/IN2: mounted on the Peltier's own heatsinks. Mirror its
        drive state -- on whenever it's actively heating or cooling,
        off when idle (see regulate_temp()).
      - Exhaust fans (one shared MOSFET): enclosure exhaust fans.
        Controlled independently based on temperature/humidity/CO2
        thresholds (see _update_ventilation()), NOT tied to whatever
        the Peltier happens to be doing at that instant -- e.g. they
        can run to vent excess humidity or CO2 even while the Peltier
        itself is idle. They trip whenever temperature, humidity, or
        CO2 goes ABOVE its configured max. Both fans always switch
        together (one MOSFET = one on/off).

    2 of the 4 relay-module channels used (BCM numbering):
      VCC  -> Pi 5V           (logic side -- powers the relay coils/optos)
      GND  -> Pi GND          (shared reference; required for INx to work)
      IN1  -> GPIO5  (pin 29) (Peltier fan 1)
      IN2  -> GPIO6  (pin 31) (Peltier fan 2)

    High-current side, per Peltier fan channel:
      12V adapter (+) -> relay COM
      relay NC        -> fan (+)   (NC, not NO -- fans are powered when
                                     the relay is DE-energized; energizing
                                     it breaks the connection and cuts
                                     fan power. See peltier_fans_on()/
                                     peltier_fans_off().)
      fan (-)         -> 12V adapter GND (common return)

    Exhaust fan MOSFET wiring (low-side switching, both fans in parallel):
      IRLZ44N Gate   -> GPIO22 (pin 15), through a ~220 ohm series
                        resistor, plus a ~10k pull-down from Gate to GND
                        so the fans stay OFF while the Pi is booting
                        and the pin is still floating.
      IRLZ44N Source -> GND, common with the 12V adapter's GND and the
                        Pi's GND.
      IRLZ44N Drain  -> exhaust fan 1 (-) AND exhaust fan 2 (-), tied
                        together.
      fan 1 (+) and fan 2 (+) -> 12V adapter (+) (matching your fans'
                        rating).
      A flyback diode across each fan's leads (cathode to fan +) is
      cheap insurance if they're bare 2-wire DC fans. Add up both
      fans' running current -- the MOSFET only sees the total, and it
      also comes out of the same 12V adapter as the relay side.
      Drive is plain on/off: GPIO HIGH = both fans on, LOW = both off
      (see exhaust_fans_on()/exhaust_fans_off()).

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

    Two enclosure vents are each driven open/closed by an SG90 micro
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

    Both vents are driven together, in lockstep, off the SAME condition
    -- see _update_ventilation(): OPEN if humidity or CO2 exceed their
    configured max, CLOSED otherwise. Vents are deliberately independent
    of temperature -- unlike the exhaust fans below (which do trip on
    too HOT), the vents only respond to humidity/CO2; temperature
    regulation is left entirely to the Peltier.

    SG90 wiring (BCM numbering):
      VENT1 servo signal -> GPIO20 (physical pin 38)
      VENT2 servo signal -> GPIO19 (physical pin 35)
      (GPIO21 and GPIO25, used for direction on the old L298N setup,
      are now free -- a servo only needs one signal wire, not two.)
      Servo GND -> Pi GND -- shared reference is required, same as
        every other actuator in this class.
      Servo V+ (red) -> a separate 5V supply, NOT the Pi's own 5V rail.
        Two SG90s moving together can pull close to 1A combined under
        load (stall current per unit is ~650mA); drawing that through
        the Pi's own 5V rail risks a brownout/reset, especially with
        everything else in this class also active. A single external
        5V supply (2A+) feeding both servos, with its GND tied to the
        Pi's GND, is the standard fix. A ~470-1000uF capacitor across
        that 5V supply's rails, close to the servos, is cheap insurance
        against the current spikes a servo draws when it starts moving.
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

    Each vent also has its own small fan mounted just outside it,
    facing outward, to actively pull air through that vent while it's
    open rather than relying on passive airflow alone -- see
    vent_fans_on()/vent_fans_off(), driven from inside open_vents()/
    close_vents() so each fan tracks its own vent's motion exactly
    (fan switches on right as that vent starts opening, off once it's
    fully closed again). These are separate from, and independent of,
    the enclosure exhaust fans (shared MOSFET) described above -- both are
    colloquially "exhaust fans" but this file calls the vent-mounted
    pair "vent fans" specifically to keep the two apart in code/logs.

    Unlike every other fan in this class, the two vent fans are driven
    directly by the Pi over PWM through an IRLZ44N logic-level N-channel
    MOSFET each (low-side switching), not through a relay -- this gives
    variable fan speed (VENT_FAN_DUTY_CYCLE) instead of a plain on/off,
    at the cost of needing its own MOSFET per fan rather than sharing
    a relay board:

      Pi GPIO      -> 100-220 ohm gate resistor -> IRLZ44N Gate
      IRLZ44N Gate -> 10k ohm resistor -> GND (pulldown -- holds the
                       MOSFET off during boot, before the GPIO is
                       configured as an output, so the fan can't
                       glitch on before Control.__init__ runs)
      IRLZ44N Source -> GND, common with the fan supply's GND and the
                         Pi's GND (shared reference across all three)
      IRLZ44N Drain  -> fan (-)
      fan (+)        -> fan supply positive, matching your fan's rated
                         voltage (does not need to be the Pi's 5V rail)
      A flyback diode across the fan's two leads (cathode to fan +) is
      cheap insurance if it's a bare 2-wire DC fan rather than a
      3/4-wire fan with its own internal driver -- most 3/4-wire PC-
      style fans already include this internally.

      VENT1 fan MOSFET Gate -> GPIO8  (pin 24) -- this is normally SPI0
                                CE0; fine to repurpose as a plain GPIO
                                as long as nothing else on the board
                                needs SPI0.
      VENT2 fan MOSFET Gate -> GPIO7  (pin 26) -- this is normally SPI0
                                CE1; same caveat as GPIO8 above.

    PWM frequency (VENT_FAN_PWM_FREQUENCY_HZ) is deliberately modest
    (not the 25kHz used for the Peltier) -- a simple 2-wire fan being
    chopped by a MOSFET doesn't need anything close to that, and a very
    high software-PWM frequency on the Pi risks jitter/CPU overhead for
    no benefit here.
    """

    RPWM_PIN = 12   # GPIO12 (pin 32) -> IBT-2 RPWM (heating direction)
    LPWM_PIN = 13   # GPIO13 (pin 33) -> IBT-2 LPWM (cooling direction)
    R_EN_PIN = 17   # GPIO17 (pin 11) -> IBT-2 R_EN (enable heating side)
    L_EN_PIN = 18   # GPIO18 (pin 12) -> IBT-2 L_EN (enable cooling side)

    FAN1_RELAY_PIN = 5    # GPIO5  (pin 29) -> 4-relay module IN1 (Peltier fan 1)
    FAN2_RELAY_PIN = 6    # GPIO6  (pin 31) -> 4-relay module IN2 (Peltier fan 2)
    # Both exhaust fans share ONE IRLZ44N gate (GPIO22, previously relay
    # IN3). GPIO27 (pin 13), previously relay IN4, is now free.
    EXHAUST_FAN_MOSFET_PIN = 22   # GPIO22 (pin 15) -> exhaust fans' shared IRLZ44N gate (via series resistor)

    WATER_VALVE_PIN = 26  # GPIO26 (pin 37) -> water top-up solenoid valve relay

    VENT1_SERVO_PIN = 20   # GPIO20 (pin 38) -> vent 1 SG90 signal
    VENT2_SERVO_PIN = 19   # GPIO19 (pin 35) -> vent 2 SG90 signal
    # GPIO21 and GPIO25 (pins 40, 22) are free -- used for direction on
    # the old L298N/DC-motor setup, but a servo only needs one signal
    # wire, not two.

    VENT1_FAN_PWM_PIN = 8   # GPIO8  (pin 24) -> vent 1 fan IRLZ44N gate (via series resistor)
    VENT2_FAN_PWM_PIN = 7   # GPIO7  (pin 26) -> vent 2 fan IRLZ44N gate (via series resistor)

    # Paired so _update_ventilation()/open_vents()/close_vents() can
    # drive both servos (and their fans) identically with a single
    # zip() loop.
    VENT_SERVO_PINS = (VENT1_SERVO_PIN, VENT2_SERVO_PIN)
    VENT_FAN_PWM_PINS = (VENT1_FAN_PWM_PIN, VENT2_FAN_PWM_PIN)

    # IN1/IN2 sit on the Peltier's own heatsinks and mirror its drive
    # state (see regulate_temp()). The exhaust fans are enclosure fans
    # on a single shared MOSFET, controlled independently based on
    # temp/humidity thresholds (see _update_ventilation()) -- they're
    # NOT tied to whether the Peltier happens to be actively driving at
    # that instant.
    PELTIER_FAN_PINS = (FAN1_RELAY_PIN, FAN2_RELAY_PIN)
    FAN_RELAY_PINS = PELTIER_FAN_PINS  # relay-switched fans only, for setup/cleanup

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

    # Exhaust fans (shared MOSFET) are re-evaluated on this cadence rather than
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

    # Servo angle (degrees) for each vent's fully closed / fully open
    # position. Tune to your actual mechanical linkage -- what angle
    # actually seats the flap closed vs. fully open. Keep both a little
    # inside the servo's 0-180 range (see class docstring) rather than
    # defaulting to the extremes; cheap SG90 clones can be inaccurate
    # or bind right at the ends of their travel.
    VENT_SERVO_CLOSED_ANGLE_DEG = 10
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
    VENT_SERVO_MOVE_TIME_S = 0.5

    # PWM frequency for the two IRLZ44N-switched vent fans. Modest on
    # purpose -- see class docstring.
    VENT_FAN_PWM_FREQUENCY_HZ = 1000

    # Duty cycle applied to a vent's paired fan while that vent is
    # open (0 while closed). Tune down from 100 for a quieter/gentler
    # airflow if full speed is more than the vent actually needs.
    VENT_FAN_DUTY_CYCLE = 100.0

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
        # Exhaust fan MOSFET gate: start LOW so the fans can't blip on
        # before exhaust_fans_off() runs below.
        GPIO.setup(self.EXHAUST_FAN_MOSFET_PIN, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.WATER_VALVE_PIN, GPIO.OUT)
        for pin in self.VENT_SERVO_PINS:
            GPIO.setup(pin, GPIO.OUT)
        for pin in self.VENT_FAN_PWM_PINS:
            GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)

        self.rpwm = GPIO.PWM(self.RPWM_PIN, self.PWM_FREQUENCY_HZ)
        self.lpwm = GPIO.PWM(self.LPWM_PIN, self.PWM_FREQUENCY_HZ)
        self.rpwm.start(0)
        self.lpwm.start(0)

        # One PWM channel per vent fan, driving its IRLZ44N gate directly
        # (software PWM works on any GPIO via RPi.GPIO, same as rpwm/lpwm
        # above -- no dedicated hardware PWM pin needed).
        self._vent_fan_pwms = tuple(
            GPIO.PWM(pin, self.VENT_FAN_PWM_FREQUENCY_HZ) for pin in self.VENT_FAN_PWM_PINS
        )
        for fan_pwm in self._vent_fan_pwms:
            fan_pwm.start(0)

        # One PWM channel per vent servo. Started at the CLOSED angle's
        # duty cycle immediately (not 0) -- unlike the fans, "no PWM
        # signal" doesn't mean "off" for a servo, it means "floppy,
        # holding nothing," which would fight the __init__ assumption
        # that the vents start out manually closed (see class
        # docstring). Actively commanding the closed angle from boot
        # reinforces that assumption instead of leaving it to chance
        # until the first _update_ventilation() call.
        self._vent_servo_pwms = tuple(
            GPIO.PWM(pin, self.VENT_SERVO_PWM_FREQUENCY_HZ) for pin in self.VENT_SERVO_PINS
        )
        for servo_pwm in self._vent_servo_pwms:
            servo_pwm.start(self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG))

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
        # Vents are open-loop (no limit-switch feedback) -- this assumes
        # they're already manually positioned fully closed before the
        # script starts, per the class docstring. There's no safe way to
        # "home" them automatically without knowing their real position.
        self._vents_open = False
        self._vent_fans_on = False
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
            "max_duty=%.0f%% humidity_min=%s%% humidity_max=%s%% co2_max=%s ppm "
            "vents=CLOSED(assumed)",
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
        the exhaust fans (see _update_ventilation());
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
            self._update_ventilation(current_temp)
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

        self._update_ventilation(current_temp)
        self._update_water_valve()
        self._log_drive_status(state, duty_cycle, current_temp, target)

    def _update_ventilation(self, current_temp):
        """
        Re-evaluates both airflow responses to temperature/humidity/CO2
        on the same throttled cadence (EXHAUST_CHECK_INTERVAL_S), since
        both need the same humidity/CO2 reads and there's no reason to
        poll the slow DHT22/SCD40 twice for two different actuators:

          - Enclosure exhaust fans (shared MOSFET) -- independent of the
            Peltier heatsink fans and of whatever state the Peltier
            itself is in. ON if current temperature exceeds temp_max,
            OR current humidity exceeds humidity_max, OR current CO2
            exceeds co2_max (each check only applied when its limit is
            set), OFF otherwise.
          - Vents (VENT1/VENT2 SG90 servos, see
            open_vents()/close_vents()) -- OPEN if current humidity
            exceeds humidity_max, OR current CO2 exceeds co2_max,
            CLOSED otherwise. Deliberately not temperature-gated at
            all, unlike the fans above -- see the class docstring.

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
        # reason a vent doesn't react to something is a limit that was
        # never actually configured, not a bug in the vent itself. temp
        # is reported here only because it still drives the exhaust
        # fans below -- the vents no longer look at it at all.
        logger.info(
            "Ventilation check: temp=%s (max=%.1f) humidity=%s (max=%s) "
            "co2=%s (max=%s) -> too_hot=%s too_humid=%s too_much_co2=%s",
            current_temp, self.temp_max, current_humidity,
            self.humidity_max, current_co2, self.co2_max,
            too_hot, too_humid, too_much_co2,
        )

        if too_hot or too_humid or too_much_co2:
            self.exhaust_fans_on()
        else:
            self.exhaust_fans_off()

        # Vents respond only to humidity/CO2 -- temperature no longer
        # factors into whether they open or close (see class docstring).
        if too_humid or too_much_co2:
            self.open_vents()
        else:
            self.close_vents()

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
            "peltier_fans=%s exhaust_fans=%s vents=%s vent_fans=%s",
            prefix, current_temp, target, target - current_temp, duty_cycle,
            "ON" if self._peltier_fans_on else "OFF",
            "ON" if self._exhaust_fans_on else "OFF",
            "OPEN" if self._vents_open else "CLOSED",
            "ON" if self._vent_fans_on else "OFF",
        )
        self._last_drive_state = state
        self._last_status_log_time = now

    def regulate_humidity(self, min_humidity, max_humidity):
        # The exhaust fans (shared MOSFET) are now actually wired up -- see
        # _update_ventilation(), called automatically from
        # regulate_temp() on every control loop tick. This method is
        # kept as a simple manual/external read; set_humidity_limits()
        # is what actually feeds the live threshold.
        current_humidity = self.sensor.get_humidity()
        return current_humidity

    def regulate_co2(self, max_co2):
        # Also wired into the exhaust fans (shared MOSFET) now -- see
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
        Turns both enclosure exhaust fans on by driving their single
        shared IRLZ44N gate HIGH. This is a MOSFET, not a relay, so it
        does NOT go through _set_relay()/RELAY_ACTIVE_LOW -- HIGH is
        always "on" here.
        """
        if not self._exhaust_fans_on:
            logger.info("Exhaust fans ON")
        GPIO.output(self.EXHAUST_FAN_MOSFET_PIN, GPIO.HIGH)
        self._exhaust_fans_on = True

    def exhaust_fans_off(self):
        """Turns both enclosure exhaust fans off (MOSFET gate LOW)."""
        if self._exhaust_fans_on:
            logger.info("Exhaust fans OFF")
        GPIO.output(self.EXHAUST_FAN_MOSFET_PIN, GPIO.LOW)
        self._exhaust_fans_on = False

    def _servo_angle_to_duty_cycle(self, angle_deg):
        """
        Converts a servo angle (0-180 degrees) to the PWM duty cycle
        percentage that produces it, using the standard 0.5-2.5ms pulse
        width convention hobby servos -- including the SG90 -- expect.
        """
        angle_deg = max(0, min(180, angle_deg))
        pulse_ms = 0.5 + (angle_deg / 180.0) * 2.0
        period_ms = 1000.0 / self.VENT_SERVO_PWM_FREQUENCY_HZ
        return (pulse_ms / period_ms) * 100.0

    def vent_fans_on(self):
        """
        Turns both vent-mounted fans on (see class docstring -- these
        are separate from the enclosure exhaust fans, shared MOSFET), by
        setting each fan's IRLZ44N gate PWM to VENT_FAN_DUTY_CYCLE.
        """
        if not self._vent_fans_on:
            logger.info("Vent fans ON")
        for fan_pwm in self._vent_fan_pwms:
            fan_pwm.ChangeDutyCycle(self.VENT_FAN_DUTY_CYCLE)
        self._vent_fans_on = True

    def vent_fans_off(self):
        """Turns both vent-mounted fans off (PWM duty cycle to 0)."""
        if self._vent_fans_on:
            logger.info("Vent fans OFF")
        for fan_pwm in self._vent_fan_pwms:
            fan_pwm.ChangeDutyCycle(0)
        self._vent_fans_on = False

    def open_vents(self):
        """
        Opens both vents by commanding their servos to
        VENT_SERVO_OPEN_ANGLE_DEG, and switches their paired fans on so
        each starts pulling air through its vent right as that vent
        begins opening. No-op if the vents are already open -- a servo
        holding its current angle costs nothing to re-command, but
        skipping the redundant call (and its VENT_SERVO_MOVE_TIME_S
        wait) avoids blocking the control loop for no reason.
        """
        if self._vents_open:
            return
        logger.info("Vents OPENING")
        self.vent_fans_on()
        target_duty_cycle = self._servo_angle_to_duty_cycle(self.VENT_SERVO_OPEN_ANGLE_DEG)
        # Logged so a servo that still doesn't move can be told apart
        # from this code path never being reached at all -- if this line
        # shows up but nothing physically moves, the problem is
        # downstream of Python (signal quality, power, or mechanical
        # load), not the control logic.
        logger.info(
            "Vents: commanding servos on pins %s to OPEN angle=%d deg (duty=%.2f%%)",
            self.VENT_SERVO_PINS, self.VENT_SERVO_OPEN_ANGLE_DEG, target_duty_cycle,
        )
        for servo_pwm in self._vent_servo_pwms:
            servo_pwm.ChangeDutyCycle(target_duty_cycle)
        time.sleep(self.VENT_SERVO_MOVE_TIME_S)
        self._vents_open = True
        logger.info("Vents OPEN")

    def close_vents(self):
        """
        Closes both vents by commanding their servos to
        VENT_SERVO_CLOSED_ANGLE_DEG -- see open_vents() for why this is
        a no-op if already closed. Fans are switched off only after
        both servos finish moving, so airflow doesn't stop before the
        vent's actually sealed.
        """
        if not self._vents_open:
            return
        logger.info("Vents CLOSING")
        target_duty_cycle = self._servo_angle_to_duty_cycle(self.VENT_SERVO_CLOSED_ANGLE_DEG)
        logger.info(
            "Vents: commanding servos on pins %s to CLOSE angle=%d deg (duty=%.2f%%)",
            self.VENT_SERVO_PINS, self.VENT_SERVO_CLOSED_ANGLE_DEG, target_duty_cycle,
        )
        for servo_pwm in self._vent_servo_pwms:
            servo_pwm.ChangeDutyCycle(target_duty_cycle)
        time.sleep(self.VENT_SERVO_MOVE_TIME_S)
        self.vent_fans_off()
        self._vents_open = False
        logger.info("Vents CLOSED")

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
            self.peltier_fans_off()
            self.exhaust_fans_off()
            self.water_valve_close()  # fail safe: don't leave the reservoir filling unattended
            self.close_vents()  # fail safe: don't leave the enclosure open to outside air unattended
            self.vent_fans_off()  # belt and braces on top of close_vents()'s own fan-off
        except Exception:
            logger.exception("Error turning off fans/water valve/vents")
        try:
            # Stopped only after the shutdown calls above, since
            # close_vents()/vent_fans_off() still need live PWM
            # channels -- both the vent fans' and the servos' -- to
            # actually command anything through.
            self.rpwm.ChangeDutyCycle(0)
            self.lpwm.ChangeDutyCycle(0)
            self.rpwm.stop()
            self.lpwm.stop()
            for fan_pwm in self._vent_fan_pwms:
                fan_pwm.ChangeDutyCycle(0)
                fan_pwm.stop()
            for servo_pwm in self._vent_servo_pwms:
                servo_pwm.stop()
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
            *self.FAN_RELAY_PINS, self.EXHAUST_FAN_MOSFET_PIN, self.WATER_VALVE_PIN,
            *self.VENT_SERVO_PINS, *self.VENT_FAN_PWM_PINS,
        ])

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.cleanup()