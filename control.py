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
        _update_ventilation()), NOT tied to whatever the Peltier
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

    Two enclosure vents are each driven open/closed by a TT DC geared
    motor, both wired through a single L298N dual H-bridge module (one
    module covers both motors -- L298N has two independent channels).
    Unlike the fans/valve above, these are open-loop: there's no limit
    switch or other feedback telling us where the vent flap physically
    is, so this class just runs the motor for VENT_MOVE_TIME_S and
    trusts that's long enough. That means the vents MUST be manually
    positioned fully closed before the script starts (see __init__),
    and the mechanism needs to reliably survive running past its own
    end stop for the remainder of that time window without binding or
    burning out the motor -- e.g. a slip clutch, a slightly undersized
    VENT_MOVE_TIME_S, or a mechanical stop the motor can stall against
    safely for a second or two (TT gear motors -- unlike the NEMA 23 +
    chopper-driver setup this replaced -- have no current limiting at
    all here, so "stall safely" matters more, not less: an L298N just
    applies raw supply voltage across the motor, so a stall pulls
    whatever current the motor's winding resistance allows, for as
    long as VENT_MOVE_TIME_S keeps running).

    Both vents are driven together, in lockstep, off the SAME condition
    -- see _update_ventilation(): OPEN if temperature is too LOW, or
    humidity or CO2 exceed their configured max, CLOSED otherwise. Note
    this is the opposite temperature condition from the exhaust fans
    (which trip on too HOT) -- that's intentional, per how this
    incubator is designed to use the vents (open them to admit outside
    air when the enclosure's running cold, alongside the Peltier's own
    heating response), not a mistake to "fix" into matching the fans.

    L298N wiring (BCM numbering):
      VENT1 motor IN1 -> GPIO20 (physical pin 38)
      VENT1 motor IN2 -> GPIO21 (physical pin 40)
      VENT2 motor IN3 -> GPIO19 (physical pin 35)
      VENT2 motor IN4 -> GPIO25 (physical pin 22)
      ENA / ENB jumpers -> left ON (installed) on the module, not wired
        to a Pi GPIO -- this ties each channel's PWM-enable input
        permanently high (always enabled, full speed) instead of
        spending two more GPIOs on speed control we don't need for a
        simple open/close vent. If your specific board doesn't have
        these as jumpers, tie ENA/ENB directly to 5V instead.
      IN1-IN4 logic level -> straight from the Pi's 3.3V GPIOs. L298N's
        logic inputs are comfortably within spec driven at 3.3V (this
        is standard practice, not a workaround, unlike the TB6600
        opto-isolated inputs this replaced).
      Pi GND -> L298N GND -- shared reference between logic and motor
        sides is required, same as every other actuator in this class.
      12V (or whatever your TT motors are rated for) -> L298N's motor
        supply input; OUT1/OUT2 -> vent 1 motor terminals; OUT3/OUT4 ->
        vent 2 motor terminals.

      Direction truth table per channel (IN1/IN2 for vent 1, IN3/IN4
      for vent 2) -- see _drive_vent_motor():
        HIGH, LOW -> spin one way ("open", as wired here)
        LOW, HIGH -> spin the other way ("close")
        LOW, LOW  -> stop (coast) -- used after each timed move
      If a vent runs backwards on your hardware, swap that vent's two
      OUT wires at the motor, or its two IN wires at the Pi -- either
      fixes it without touching code.

      L298N has a real voltage drop across its internal transistors
      (commonly ~2V total, well above what a MOSFET-based driver would
      cost you) -- for TT motors, which are commonly rated as low as
      3-6V, that drop eats a large fraction of your supply. If motion
      seems weak/slow, that's often why; supplying a bit above the
      motor's rated voltage (within its safe maximum) is the usual fix,
      or swap to a MOSFET-based driver if this matters a lot for your
      specific motors.

      Sizing the motor PSU: rate it for BOTH vents' motors drawing
      current at once, not just one -- open_vents()/close_vents() drive
      both together, so peak current draw is roughly double a single
      motor's stall current, not one motor's rating with headroom to
      spare.

    Each vent also has its own small fan mounted just outside it,
    facing outward, to actively pull air through that vent while it's
    open rather than relying on passive airflow alone -- see
    vent_fans_on()/vent_fans_off(), driven from inside open_vents()/
    close_vents() so each fan tracks its own vent's motion exactly
    (fan switches on right as that vent starts opening, off once it's
    fully closed again). These are separate from, and independent of,
    the enclosure exhaust fans (IN3/IN4) described above -- both are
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
    FAN3_RELAY_PIN = 22   # GPIO22 (pin 15) -> 4-relay module IN3 (exhaust fan 1)
    FAN4_RELAY_PIN = 27   # GPIO27 (pin 13) -> 4-relay module IN4 (exhaust fan 2)

    WATER_VALVE_PIN = 26  # GPIO26 (pin 37) -> water top-up solenoid valve relay

    VENT1_MOTOR_IN1_PIN = 20   # GPIO20 (pin 38) -> vent 1 L298N IN1
    VENT1_MOTOR_IN2_PIN = 21   # GPIO21 (pin 40) -> vent 1 L298N IN2
    VENT2_MOTOR_IN1_PIN = 19   # GPIO19 (pin 35) -> vent 2 L298N IN3
    VENT2_MOTOR_IN2_PIN = 25   # GPIO25 (pin 22) -> vent 2 L298N IN4

    VENT1_FAN_PWM_PIN = 8   # GPIO8  (pin 24) -> vent 1 fan IRLZ44N gate (via series resistor)
    VENT2_FAN_PWM_PIN = 7   # GPIO7  (pin 26) -> vent 2 fan IRLZ44N gate (via series resistor)

    # Paired so _update_ventilation()/open_vents()/close_vents() can
    # drive both motors (and their fans) identically with a single
    # zip() loop -- one (IN1, IN2) pin pair per vent's L298N channel.
    VENT_MOTOR_PINS = (
        (VENT1_MOTOR_IN1_PIN, VENT1_MOTOR_IN2_PIN),
        (VENT2_MOTOR_IN1_PIN, VENT2_MOTOR_IN2_PIN),
    )
    VENT_FAN_PWM_PINS = (VENT1_FAN_PWM_PIN, VENT2_FAN_PWM_PIN)

    # IN1/IN2 sit on the Peltier's own heatsinks and mirror its drive
    # state (see regulate_temp()). IN3/IN4 are enclosure exhaust fans,
    # controlled independently based on temp/humidity thresholds (see
    # _update_ventilation()) -- they're NOT tied to whether the Peltier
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

    # How long to run a vent's motor to drive it fully open (same
    # duration used for fully closed, in the opposite direction). This
    # is the DC-motor equivalent of the old stepper's step count: tune
    # it to your actual mechanism -- gear ratio, linkage travel, motor
    # RPM at your supply voltage -- with enough margin to reliably
    # reach the physical end stop and stall against it briefly, since
    # there's no feedback to verify position against. Too short leaves
    # the vent partway open/closed; too long just means a longer stall
    # against the end stop each time (see class docstring re: TT motors
    # having no current limiting, unlike the driver this replaced).
    # Get it right on the bench first.
    VENT_MOVE_TIME_S = 2.0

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
        GPIO.setup(self.WATER_VALVE_PIN, GPIO.OUT)
        for in1, in2 in self.VENT_MOTOR_PINS:
            GPIO.setup(in1, GPIO.OUT, initial=GPIO.LOW)
            GPIO.setup(in2, GPIO.OUT, initial=GPIO.LOW)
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
        the exhaust fans (IN3/IN4, see _update_ventilation());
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

          - Enclosure exhaust fans (IN3/IN4) -- independent of the
            Peltier heatsink fans and of whatever state the Peltier
            itself is in. ON if current temperature exceeds temp_max,
            OR current humidity exceeds humidity_max, OR current CO2
            exceeds co2_max (each check only applied when its limit is
            set), OFF otherwise.
          - Vents (VENT1/VENT2 TT gear motors via L298N, see
            open_vents()/close_vents()) -- OPEN if current temperature
            is BELOW temp_min, OR current humidity exceeds
            humidity_max, OR current CO2 exceeds co2_max, CLOSED
            otherwise. The temperature condition is deliberately the
            opposite of the fans' (cold, not hot) -- see the class
            docstring.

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
        too_cold = current_temp is not None and current_temp < self.temp_min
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

        if too_cold or too_humid or too_much_co2:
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
        # The exhaust fans (IN3/IN4) are now actually wired up -- see
        # _update_ventilation(), called automatically from
        # regulate_temp() on every control loop tick. This method is
        # kept as a simple manual/external read; set_humidity_limits()
        # is what actually feeds the live threshold.
        current_humidity = self.sensor.get_humidity()
        return current_humidity

    def regulate_co2(self, max_co2):
        # Also wired into the exhaust fans (IN3/IN4) now -- see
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

    def _drive_vent_motor(self, in1_pin, in2_pin, opening):
        """
        Runs one vent's TT motor for VENT_MOVE_TIME_S in the direction
        given by `opening` (True = "open" as wired here, False =
        "close" -- swap OUT wires at the motor, or IN wires at the Pi,
        if a given vent runs backwards on your hardware), then stops it
        (both pins LOW -> coast).

        Blocks for VENT_MOVE_TIME_S. That's fine here: this only ever
        runs on the control loop's own background thread, same as
        every other actuator call in this class.
        """
        GPIO.output(in1_pin, GPIO.HIGH if opening else GPIO.LOW)
        GPIO.output(in2_pin, GPIO.LOW if opening else GPIO.HIGH)
        time.sleep(self.VENT_MOVE_TIME_S)
        GPIO.output(in1_pin, GPIO.LOW)
        GPIO.output(in2_pin, GPIO.LOW)

    def vent_fans_on(self):
        """
        Turns both vent-mounted fans on (see class docstring -- these
        are separate from the enclosure exhaust fans, IN3/IN4), by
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
        Opens both vents by running their TT motors for VENT_MOVE_TIME_S
        in the "open" direction, and switches their paired fans on so
        each starts pulling air through its vent right as that vent
        begins opening. No-op if the vents are already open -- unlike
        the relay-driven fans/valve, which can safely re-confirm their
        state every call, these motors are open-loop with no limit
        switch: blindly re-issuing the same move on every check would
        just keep re-stalling the motor against its end stop instead of
        doing nothing harmlessly.
        """
        if self._vents_open:
            return
        logger.info("Vents OPENING")
        self.vent_fans_on()
        for in1, in2 in self.VENT_MOTOR_PINS:
            self._drive_vent_motor(in1, in2, opening=True)
        self._vents_open = True
        logger.info("Vents OPEN")

    def close_vents(self):
        """
        Closes both vents -- see open_vents() for why this is a no-op
        if already closed. Fans are switched off only after both
        motors finish closing, so airflow doesn't stop before the
        vent's actually sealed.
        """
        if not self._vents_open:
            return
        logger.info("Vents CLOSING")
        for in1, in2 in self.VENT_MOTOR_PINS:
            self._drive_vent_motor(in1, in2, opening=False)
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
            # close_vents()/vent_fans_off() still need a live PWM
            # channel to zero the vent fans' duty cycle through.
            self.rpwm.ChangeDutyCycle(0)
            self.lpwm.ChangeDutyCycle(0)
            self.rpwm.stop()
            self.lpwm.stop()
            for fan_pwm in self._vent_fan_pwms:
                fan_pwm.ChangeDutyCycle(0)
                fan_pwm.stop()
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
            *self.FAN_RELAY_PINS, self.WATER_VALVE_PIN,
            *[pin for pair in self.VENT_MOTOR_PINS for pin in pair],
            *self.VENT_FAN_PWM_PINS,
        ])

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.cleanup()