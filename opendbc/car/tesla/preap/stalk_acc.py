"""Stalk-emulated adaptive cruise for pre-AP without a comma Pedal.

The car has no friction-brake actuator openpilot can command and no stock
adaptive cruise. What it does have is dumb stock cruise whose set speed the
driver changes with stalk up/down, and NAP already spoofs that stalk
(0x45 STW_ACTN_RQ) to engage/cancel stock cruise. This controller closes
the loop the way a driver would: the longitudinal planner (vision/radar
lead, capped at the driver-set maximum) asks for an acceleration, and we
tap cruise down/up one unit at a time until the stock set speed matches
where the planner wants the car.

Safety shape:
- One-unit steps only (never the 5-unit second detent), rate limited.
- Never steps the set speed above the driver-set maximum.
- Never steps below the stock-cruise minimum; below that the driver must
  brake. Regen/dumb-cruise decel only -- no friction brake claim.
- Readback-verified: if DI_cruiseSet does not move after steps, stepping
  pauses instead of running away against a cruise that is not listening.
- Driver stalk input, gas, brake, cancel, or cruise not ENABLED all stop
  stepping immediately. Panda independently bounds the same messages.
"""
import math

# STW_ACTN_RQ SpdCtrlLvr_Stat values (values.py CruiseButtons); duplicated
# here so this pure module stays importable without the full car stack.
DECEL_SET = 32   # DN_1ST, one unit down
RES_ACCEL = 16   # UP_1ST, one unit up

# Stock cruise will not hold below roughly this speed; stepping the set
# speed under it just drops cruise. Units are the car's display units.
MIN_SET_SPEED = {"MPH": 18.0, "KPH": 29.0}
# Seconds of planner accel projected into a desired set-speed offset.
ACCEL_PROJECTION_S = 3.0
# Deadband in display units before a step is worth sending.
STEP_DEADBAND = 0.8
# Minimum frames (100 Hz) between steps.
DOWN_INTERVAL_FRAMES = 50      # 0.5 s per 1-unit down step
DOWN_FAST_INTERVAL_FRAMES = 25  # hard planner decel: 0.25 s
UP_INTERVAL_FRAMES = 70        # 0.7 s per 1-unit up step (gentle resume)
# If this many steps produce no DI_cruiseSet movement, pause this long.
UNANSWERED_STEP_LIMIT = 4
UNANSWERED_PAUSE_FRAMES = 500  # 5 s
# Driver stalk input wins: no stepping for this long after a real press.
DRIVER_STALK_PAUSE_FRAMES = 300  # 3 s


class StalkACC:
  """Pure step-decision state machine. One update per carcontroller frame."""

  def __init__(self):
    self.last_step_frame = -10**9
    self.last_direction = 0
    self.unanswered_steps = 0
    self.pause_until_frame = -1
    self.driver_pause_until_frame = -1
    self.expected_set = None  # display units, after our steps
    self.last_seen_set = None

  def note_driver_stalk(self, frame):
    self.driver_pause_until_frame = frame + DRIVER_STALK_PAUSE_FRAMES
    self.expected_set = None
    self.unanswered_steps = 0

  def reset(self):
    self.__init__()

  def update(self, *, frame, active, accel, v_ego_units, set_speed_units,
             max_speed_units, speed_units, di_cruise_state,
             gas_pressed, brake_pressed):
    """Return a CruiseButtons value to spoof this frame, or None.

    Speeds are in display units (mph or kph per speed_units).
    active: planner longitudinal is live (longActive + engaged).
    accel: planner/PID accel request, m/s^2.
    set_speed_units: DI_cruiseSet readback, or None if unknown.
    max_speed_units: driver-set maximum (vCruise), never exceeded.
    """
    if not active or di_cruise_state != "ENABLED" or gas_pressed or brake_pressed:
      self.expected_set = None
      self.unanswered_steps = 0
      return None
    if set_speed_units is None or max_speed_units is None:
      return None
    if not all(math.isfinite(x) for x in (accel, v_ego_units, set_speed_units, max_speed_units)):
      return None
    if frame < self.pause_until_frame or frame < self.driver_pause_until_frame:
      return None

    # Readback tracking: did the set speed move the way we stepped it?
    if self.last_seen_set is not None and set_speed_units != self.last_seen_set:
      self.unanswered_steps = 0
      self.expected_set = set_speed_units
    self.last_seen_set = set_speed_units

    min_set = MIN_SET_SPEED.get(speed_units, MIN_SET_SPEED["MPH"])
    # Where the planner wants the car, projected, capped at driver max and
    # floored at the stock-cruise minimum.
    desired = v_ego_units + accel * ACCEL_PROJECTION_S * (2.23694 if speed_units == "MPH" else 3.6)
    desired = max(min_set, min(desired, max_speed_units))

    if desired <= set_speed_units - STEP_DEADBAND and set_speed_units > min_set:
      direction = -1
      interval = DOWN_FAST_INTERVAL_FRAMES if accel < -1.0 else DOWN_INTERVAL_FRAMES
    elif desired >= set_speed_units + STEP_DEADBAND and set_speed_units < max_speed_units:
      direction = 1
      interval = UP_INTERVAL_FRAMES
    else:
      return None

    if frame - self.last_step_frame < interval:
      return None

    # A step up must never take the set speed past the driver maximum.
    if direction > 0 and set_speed_units + 1.0 > max_speed_units + 0.01:
      return None

    if self.unanswered_steps >= UNANSWERED_STEP_LIMIT:
      self.pause_until_frame = frame + UNANSWERED_PAUSE_FRAMES
      self.unanswered_steps = 0
      self.expected_set = None
      return None

    self.last_step_frame = frame
    self.last_direction = direction
    self.unanswered_steps += 1
    self.expected_set = set_speed_units + direction
    return DECEL_SET if direction < 0 else RES_ACCEL
