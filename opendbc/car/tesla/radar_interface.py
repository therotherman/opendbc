from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.tesla.values import DBC, CAR, CANBUS

RADAR_START_ADDR = 0x410
RADAR_MSG_COUNT = 80  # 40 points * 2 messages each

# Bosch radar is only on specific older vehicles and uses different CAN messages
BOSCH_RADAR_CARS = (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_X_HW1, CAR.TESLA_MODEL_X_HW2)
BOSCH_NUM_POINTS = 32
BOSCH_RADAR_POINT_FRQ = 8
BOSCH_HW1_RADAR_POINT_FRQ = 10  # 9-12 Hz observed on HW1 (upstream PR #4130); HW2 unmeasured, left at 8
BOSCH_TRIGGER_MSG = 878
# The Bosch frame may be repeated between triggers, but never for long: past this age
# the radar is reported as a CAN error instead of republishing stale points
BOSCH_MAX_FRAME_AGE_NANOS = 500_000_000
BOSCH_STARTUP_GRACE_NANOS = 2_000_000_000  # no frame at all within this long is also a CAN error
# HW1 radar takes ~5 s after ignition to start sending (PR #4130); 10 s is margin on top of that
BOSCH_HW1_STARTUP_GRACE_NANOS = 10_000_000_000
HW1_CARS = (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1)


def _is_bosch_radar(CP):
  return CP.carFingerprint in BOSCH_RADAR_CARS


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  is_bosch = _is_bosch_radar(CP)

  if is_bosch:
    num_points = BOSCH_NUM_POINTS
    freq = BOSCH_HW1_RADAR_POINT_FRQ if CP.carFingerprint in HW1_CARS else BOSCH_RADAR_POINT_FRQ
    messages = [('TeslaRadarSguInfo', freq)]
  else:
    messages = [('RadarStatus', 16)]
    num_points = RADAR_MSG_COUNT // 2
    freq = 16

  for i in range(num_points):
    messages.extend([
      (f'RadarPoint{i}_A', freq),
      (f'RadarPoint{i}_B', freq),
    ])

  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, CANBUS.radar)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.bosch_radar = _is_bosch_radar(CP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)

    if self.bosch_radar:
      self.trigger_msg = BOSCH_TRIGGER_MSG
      self.num_points = BOSCH_NUM_POINTS
    else:
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1
      self.num_points = RADAR_MSG_COUNT // 2

    self.last_radar_data: structs.RadarData | None = None
    self.last_radar_nanos: int | None = None
    self.first_update_nanos: int | None = None
    self.bosch_frame_seen = False
    self.radar_dead = False  # diagnostic logging only, never control
    self.radar_fault_log_prev: tuple[bool, bool] | None = None
    self.radar_raw_log_prev: tuple[int, int, bool] | None = None  # diagnostic logging only, never control
    self.startup_grace_nanos = BOSCH_HW1_STARTUP_GRACE_NANOS if CP.carFingerprint in HW1_CARS else BOSCH_STARTUP_GRACE_NANOS

  def update(self, can_strings):
    ret = super().update(can_strings)

    # Bosch trigger is below the 20 Hz liveTracks service freq, so repeat the last frame,
    # but only while it is fresh. Timestamps come from the CAN data itself, so this also holds in replay.
    if self.rcp is not None and self.bosch_radar:
      now_nanos = max((t for t, _ in can_strings), default=None)
      if now_nanos is not None and self.first_update_nanos is None:
        self.first_update_nanos = now_nanos

      if ret is not None:
        if not self.bosch_frame_seen:  # edges only, diagnostic
          carlog.warning("tesla bosch radar: first frame")
        elif self.radar_dead:
          carlog.warning("tesla bosch radar: frame received again after canError")
        self.radar_dead = False
        self.last_radar_data = ret
        self.last_radar_nanos = now_nanos
        self.bosch_frame_seen = True
        return ret

      if now_nanos is None:
        return self.last_radar_data
      if self.last_radar_data is not None and self.last_radar_nanos is not None:
        if now_nanos - self.last_radar_nanos <= BOSCH_MAX_FRAME_AGE_NANOS:
          return self.last_radar_data
      elif not self.bosch_frame_seen and self.first_update_nanos is not None and now_nanos - self.first_update_nanos <= self.startup_grace_nanos:
        return None

      # Radar died silently (or never arrived): drop the points and fault, do not republish forever
      if not self.radar_dead:  # edge only: this path repeats every update while dead
        carlog.warning(f"tesla bosch radar: canError, {'frame stale' if self.bosch_frame_seen else 'no frame within startup grace'}")
        self.radar_dead = True
      self.last_radar_data = None
      self.pts.clear()
      ret = structs.RadarData()
      ret.errors.canError = True
      return ret

    return ret

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.bosch_radar:
      radar_status = rcp.vl['TeslaRadarSguInfo']
      faults = (bool(radar_status['RADC_HWFail']), bool(radar_status['RADC_SensorDirty']))
      if faults != self.radar_fault_log_prev:  # edges only, diagnostic; fault handling unchanged
        carlog.warning(f"tesla bosch radar: hw_fail={faults[0]} sensor_dirty={faults[1]}")
        self.radar_fault_log_prev = faults
      # Raw misalignment/SGU values, change-only. The Bosch DBC gives them no scale or
      # units (unlike the Continental rad), so log them raw and uninterpreted: they are
      # evidence for a capture, never a fault or control input here.
      raw = (int(radar_status['RADC_VerticalMisalignment']), int(radar_status['RADC_HorizontMisalignment']), bool(radar_status['RADC_SGUFail']))
      if raw != self.radar_raw_log_prev:
        carlog.warning(f"tesla bosch radar: raw vertical_misalignment={raw[0]} horizont_misalignment={raw[1]} sgu_fail={raw[2]} (units unproven)")
        self.radar_raw_log_prev = raw
      if radar_status['RADC_HWFail'] or radar_status['RADC_SensorDirty']:
        ret.errors.radarFault = True
    else:
      radar_status = rcp.vl['RadarStatus']
      if radar_status['shortTermUnavailable']:
        ret.errors.radarUnavailableTemporary = True
      if radar_status['sensorBlocked'] or radar_status['vehDynamicsError']:
        ret.errors.radarFault = True

    for i in range(self.num_points):
      msg_a = rcp.vl[f'RadarPoint{i}_A']
      msg_b = rcp.vl[f'RadarPoint{i}_B']

      # Make sure msg A and B are together. If they are not, the point is not one
      # measurement: drop the old track instead of republishing its last position.
      if msg_a['Index'] != msg_b['Index2']:
        if i in self.pts:
          del self.pts[i]
        continue

      if not msg_a['Tracked']:
        if i in self.pts:
          del self.pts[i]
        continue

      if self.bosch_radar and (msg_a['LongDist'] > 250.0 or msg_a['LongDist'] <= 0 or msg_a['ProbExist'] < 50.0):
        if i in self.pts:
          del self.pts[i]
        continue

      if i not in self.pts:
        self.pts[i] = structs.RadarData.RadarPoint()
        self.pts[i].trackId = self.track_id
        self.track_id += 1

      self.pts[i].dRel = msg_a['LongDist']
      self.pts[i].yRel = msg_a['LatDist']
      self.pts[i].vRel = msg_a['LongSpeed']

    ret.points = list(self.pts.values())
    return ret
