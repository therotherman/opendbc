import re
import unittest
from collections import defaultdict
from unittest.mock import patch

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.fingerprints import FW_VERSIONS
from opendbc.car.tesla.radar_interface import RADAR_START_ADDR, RadarInterface
from opendbc.car.tesla.values import CANBUS, CAR, FW_QUERY_CONFIG, TeslaLegacyParams, TeslaSafetyFlags

Ecu = CarParams.Ecu

# Fields prefixed unknown_* we observe structurally but don't know the meaning of.
# Only `platform` has evidence-backed semantic meaning (matches car_model in FW_VERSIONS).
#
# unknown_prefix is everything before the comma; we don't split it because we don't know what its
# parts mean, but observed shape is: <family>_<package>_<triplet> (<build>), e.g.
#   TeMYG4 _ Main     _ 0.0.0 (78)     or     TeM3 _ SP_XP002p2 _ 0.0.0 (23)
#   family   package    triplet build           family  package    triplet build
#
# After the comma, the version string decomposes into:
#   platform             : E/Y/X = car model (Model 3 / Y / X). The only field with known meaning.
#   variant_code         : differentiator WITHIN a platform — hardware/trim/calibration bits packed
#                          into <digit?><letters?><3-digit series>, e.g. '4HP015', '4003', 'L014',
#                          'PR003'. We don't fully know what the parts mean individually, but the
#                          whole string identifies a specific variant within the car model.
#   software_major/minor : numeric components after the first '.' — conventional release numbers.
#                          minor is optional (e.g. 'E4S014.27' has no minor).
#
# Suspected (not confirmed): for M3/MY, `TeM3_*` outer + no-leading-digit variant_code == HW3, and
# `TeMYG4_*` outer + leading-'4' variant_code == HW4 (the 'G4' in TeMYG4 likely denotes Gen 4).
#
# Example full parse of 'TeMYG4_Main_0.0.0 (78),E4HP015.05.0':
#   unknown_prefix='TeMYG4_Main_0.0.0 (78)'
#   platform=E  variant_code=4HP015  software_major=05  software_minor=0
FW_RE = re.compile(
  rb'^(?P<unknown_prefix>.+),' +
  rb'(?P<platform>[EYX])' +
  rb'(?P<variant_code>\d?[A-Z]*\d{3})' +
  rb'\.(?P<software_major>\d+)' +
  rb'(?:\.(?P<software_minor>\d+))?$'
)

PLATFORM_TO_CAR = {
  b'E': CAR.TESLA_MODEL_3,
  b'Y': CAR.TESLA_MODEL_Y,
  b'X': CAR.TESLA_MODEL_X,
}

MODERN_PLATFORMS = set(PLATFORM_TO_CAR.values())

RAW_FW = {
  b'\x01\x0113\x04\x00\x01\x00\x00\x00\t\x00\x00\x00\x01\x00\x00\xff\xff',
  b'\x01\x0113\x04\x00\x01\x00\x00\x01\x01\x00\x00\x00\x00\x00\x00\xff\xff',
}


class TestTeslaFingerprint(unittest.TestCase):
  def test_fw_platform_code(self):
    # Every EPS FW must parse and its platform letter must match the car it's filed under.
    for car_model, ecus in FW_VERSIONS.items():
      if car_model not in MODERN_PLATFORMS:
        continue
      for fw in ecus.get((Ecu.eps, 0x730, None), []):
        if fw in RAW_FW:
          continue
        m = FW_RE.match(fw)

        assert m is not None, f"Unparsable FW: {fw}"
        assert PLATFORM_TO_CAR[m['platform']] == car_model, f"Platform letter {m['platform']!r} != {car_model.value}: {fw}"

  def test_radar_detection(self):
    # Test radar availability detection for cars with radar DBC defined
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_3, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  def test_no_radar_car(self):
    # Model X doesn't have radar DBC defined, should always be unavailable
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_X, fingerprint, [], False, False, False)
      assert CP.radarUnavailable  # Always unavailable since no radar DBC


class TestTeslaHW1LongitudinalOptIn(unittest.TestCase):
  def test_hw1_default_off(self):
    for car in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1):
      for alpha_long, is_release, expected in ((False, False, False), (False, True, False),
                                                (True, True, False), (True, False, True)):
        CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], alpha_long, is_release, False)
        assert CP.alphaLongitudinalAvailable
        assert CP.openpilotLongitudinalControl == expected, (car, alpha_long, is_release)
        assert bool(CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.LONG_CONTROL.value) == expected
        assert CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.FLAG_HW1.value

  def test_hw23_unchanged(self):
    # HW2/HW3 keep forced longitudinal; only HW1 gained an opt-in
    for car in (CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_X_HW2, CAR.TESLA_MODEL_S_HW3):
      CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, True, False)
      assert CP.openpilotLongitudinalControl
      assert CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.LONG_CONTROL.value


class TestBoschRadarStaleness(unittest.TestCase):
  def _radar(self):
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, False)
    ri = RadarInterface(CP)
    assert ri.bosch_radar and ri.rcp is not None
    self.frames = []
    patcher = patch.object(RadarInterfaceBase, "update", lambda _self, _can: self.frames.pop(0))
    patcher.start()
    self.addCleanup(patcher.stop)
    return ri

  def test_fresh_repeat_then_can_error(self):
    ri = self._radar()
    frame = structs.RadarData()
    self.frames = [frame, None, None, None]
    assert ri.update([(0, [])]) is frame
    assert ri.update([(400_000_000, [])]) is frame  # fresh enough to repeat
    stale = ri.update([(600_000_000, [])])
    assert stale is not None and stale.errors.canError and len(stale.points) == 0
    assert ri.update([(700_000_000, [])]).errors.canError  # stays faulted, no stale points

  def test_recovery_and_startup(self):
    ri = self._radar()
    frame = structs.RadarData()
    self.frames = [None, None, None, frame]
    assert ri.update([(0, [])]) is None  # startup grace
    assert ri.update([(6_000_000_000, [])]) is None  # HW1 radar takes ~5 s to start; 10 s grace
    assert ri.update([(11_000_000_000, [])]).errors.canError  # never arrived
    assert ri.update([(11_100_000_000, [])]) is frame  # a real frame recovers it

  def test_grace_and_staleness_boundaries(self):
    ri = self._radar()
    frame = structs.RadarData()
    self.frames = [None, None, None, None, frame]
    assert ri.update([(0, [])]) is None
    assert ri.update([(9_999_000_000, [])]) is None  # 9.999 s: still grace
    assert ri.update([(10_000_000_000, [])]) is None  # exactly 10 s: grace is inclusive
    assert ri.update([(10_001_000_000, [])]).errors.canError  # 10.001 s: never arrived
    assert ri.update([(10_100_000_000, [])]) is frame  # recovery
    ri = self._radar()
    self.frames = [frame, None, None, frame]
    assert ri.update([(0, [])]) is frame
    assert ri.update([(500_000_000, [])]) is frame  # 500 ms: still fresh enough to repeat
    assert ri.update([(501_000_000, [])]).errors.canError  # 501 ms: stale, points dropped
    assert ri.update([(600_000_000, [])]) is frame  # recovery after staleness

  def test_radar_diagnostic_logging_edges_only(self):
    with patch("opendbc.car.tesla.radar_interface.carlog") as log:
      ri = self._radar()
      frame = structs.RadarData()
      self.frames = [frame, frame, None, None, frame]
      ri.update([(0, [])])  # first frame
      ri.update([(100_000_000, [])])  # ordinary frame: no log
      ri.update([(700_000_000, [])])  # stale: canError edge
      ri.update([(800_000_000, [])])  # still dead: no repeat log
      ri.update([(900_000_000, [])])  # recovery edge
      assert log.warning.call_count == 3
      fake = _FakeParser()
      ri._update(fake, set())
      ri._update(fake, set())  # unchanged healthy: no repeat log
      fake.vl["TeslaRadarSguInfo"]["RADC_SensorDirty"] = 1
      assert ri._update(fake, set()).errors.radarFault
      ri._update(fake, set())
      fake.vl["TeslaRadarSguInfo"]["RADC_SensorDirty"] = 0
      fake.vl["TeslaRadarSguInfo"]["RADC_HWFail"] = 1
      assert ri._update(fake, set()).errors.radarFault
      assert log.warning.call_count == 7  # + initial faults, initial raw misalignment, dirty, hw-fail only
      fake.vl["TeslaRadarSguInfo"]["RADC_HorizontMisalignment"] = 123
      fake.vl["TeslaRadarSguInfo"]["RADC_SGUFail"] = 1
      ri._update(fake, set())  # raw change: one diagnostic log
      ri._update(fake, set())
      assert log.warning.call_count == 8
      fake.vl["TeslaRadarSguInfo"]["RADC_HWFail"] = 0
      assert not ri._update(fake, set()).errors.radarFault  # SGUFail/misalignment are diagnostics, never a fault here

  def test_mismatched_point_halves_drop_the_point(self):
    # A point whose A and B halves disagree (Index != Index2) is not one measurement:
    # drop the old track instead of republishing its last position
    ri = self._radar()
    fake = _FakeParser()
    msg_a, msg_b = fake.vl["RadarPoint0_A"], fake.vl["RadarPoint0_B"]
    msg_a.update({"Index": 1, "Tracked": 1, "LongDist": 30.0, "ProbExist": 99.0})
    msg_b["Index2"] = 1
    assert [p.dRel for p in ri._update(fake, set()).points] == [30.0]
    msg_a.update({"Index": 2, "LongDist": 40.0})  # A moved on, B did not
    assert len(ri._update(fake, set()).points) == 0
    msg_b["Index2"] = 2  # whole again: a new track
    points = ri._update(fake, set()).points
    assert [p.dRel for p in points] == [40.0]


class _FakeParser:
  def __init__(self):
    self.vl = defaultdict(lambda: defaultdict(float))
    self.can_valid = True


class TestTeslaHW1CarState(unittest.TestCase):
  def _cs(self):
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, False)
    return CarState(CP)

  def _parsers(self, steering_type=0, hold=1, speed_kph=50.0, cruise=2):
    parsers = {b: _FakeParser() for b in (Bus.party, Bus.ap_party, Bus.pt, Bus.ap_pt, Bus.chassis)}
    parsers[Bus.ap_party].vl["DAS_steeringControl"]["DAS_steeringControlType"] = steering_type
    parsers[Bus.chassis].vl["DI_state"]["DI_vehicleHoldState"] = hold
    parsers[Bus.chassis].vl["DI_state"]["DI_cruiseState"] = cruise
    parsers[Bus.chassis].vl["ESP_B"]["ESP_vehicleSpeed"] = speed_kph
    return parsers

  def _update(self, **kwargs):
    return self._cs().update_legacy(self._parsers(**kwargs))

  def test_stock_autosteer_conflict(self):
    assert not self._update(steering_type=0).invalidLkasSetting  # TACC alone, pending
    assert not self._update(steering_type=1).invalidLkasSetting  # double pull: factory, chosen
    assert not self._update(steering_type=2).invalidLkasSetting  # LKAS has its own event
    assert not self._update(steering_type=3).invalidLkasSetting  # emergency lane keep

  def test_hw1_driver_selection_truth_table(self):
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, False)
    cs = CarState(CP)
    # Regular single pull: factory only, comma never engages
    assert cs.update_hw1_driver_mode(True, 0) == "pending"
    for _ in range(200):
      mode = cs.update_hw1_driver_mode(True, 0)
    assert mode == "factory"
    assert cs.update_hw1_driver_mode(False, 0) == "off"
    # Double pull: camera angle control is factory at once
    assert cs.update_hw1_driver_mode(True, 0) == "pending"
    assert cs.update_hw1_driver_mode(True, 1) == "factory"
    assert cs.update_hw1_driver_mode(False, 0) == "off"
    # Double down where the first down engages TACC, second lands in the window
    assert cs.update_hw1_driver_mode(False, 0, stalk=32) == "off"
    cs.update_hw1_driver_mode(False, 0, stalk=0)
    assert cs.update_hw1_driver_mode(True, 0) == "pending"
    cs.update_hw1_driver_mode(True, 0, stalk=32)
    cs.update_hw1_driver_mode(True, 0, stalk=0)
    for _ in range(200):
      mode = cs.update_hw1_driver_mode(True, 0)
    assert mode == "comma"
    # Speed adjustments while comma drives do nothing; late factory blocks both
    cs.update_hw1_driver_mode(True, 0, stalk=32); cs.update_hw1_driver_mode(True, 0, stalk=0)
    cs.update_hw1_driver_mode(True, 0, stalk=32)
    assert cs.update_hw1_driver_mode(True, 0) == "comma"
    assert cs.update_hw1_driver_mode(True, 1) == "blocked"
    assert cs.update_hw1_driver_mode(False, 0) == "off"
    # Double down that does not engage: armed, single pull completes it; arm expires
    for stalk in (32, 0, 8, 0):
      cs.update_hw1_driver_mode(False, 0, stalk=stalk)
    assert cs.hw1_armed
    assert cs.update_hw1_driver_mode(True, 0) == "pending"
    for _ in range(200):
      mode = cs.update_hw1_driver_mode(True, 0)
    assert mode == "comma"
    cs.update_hw1_driver_mode(False, 0)
    for stalk in (32, 0, 32, 0):
      cs.update_hw1_driver_mode(False, 0, stalk=stalk)
    for _ in range(1001):
      cs.update_hw1_driver_mode(False, 0)
    assert not cs.hw1_armed
    # A held down is one press, and two slow downs are not a double
    for _ in range(50):
      cs.update_hw1_driver_mode(False, 0, stalk=32)
    assert not cs.hw1_armed

  def test_hw1_autopark_down_edges_match_panda(self):
    # Panda ignores stalk-down edges during Autopark; cruise reads False then (caller masks it)
    cs = self._cs()
    for stalk in (32, 0, 32, 0):  # double down during Autopark arms neither side
      cs.update_hw1_driver_mode(False, 0, stalk=stalk, autopark=True)
    assert not cs.hw1_armed and cs.hw1_last_down_frame is None
    assert cs.update_hw1_driver_mode(True, 0) == "pending"
    for _ in range(200):
      mode = cs.update_hw1_driver_mode(True, 0)
    assert mode == "factory"  # factory/no comma, not a Python-vs-panda mismatch

    cs = self._cs()  # one down in Autopark cannot pair with one after it
    for stalk in (32, 0):
      cs.update_hw1_driver_mode(False, 0, stalk=stalk, autopark=True)
    cs.update_hw1_driver_mode(False, 0, stalk=32)
    assert not cs.hw1_armed

    cs = self._cs()  # stalk held down across Autopark exit: down-prev was updated, no phantom edge
    for _ in range(10):
      cs.update_hw1_driver_mode(False, 0, stalk=32, autopark=True)
    for _ in range(10):
      cs.update_hw1_driver_mode(False, 0, stalk=32)
    assert not cs.hw1_armed and cs.hw1_last_down_frame is None
    cs.update_hw1_driver_mode(False, 0, stalk=0)
    cs.update_hw1_driver_mode(False, 0, stalk=32)  # first real press only
    assert not cs.hw1_armed

    cs = self._cs()  # normal double down still works, and Autopark does not clear a pre-existing arm (panda doesn't)
    for stalk in (32, 0, 32, 0):
      cs.update_hw1_driver_mode(False, 0, stalk=stalk)
    assert cs.hw1_armed
    for _ in range(10):
      cs.update_hw1_driver_mode(False, 0, autopark=True)
    assert cs.hw1_armed
    assert cs.update_hw1_driver_mode(True, 0) == "pending"
    for _ in range(200):
      mode = cs.update_hw1_driver_mode(True, 0)
    assert mode == "comma"

  def test_hw1_blocked_alert_persists_until_cruise_off(self):
    cs = self._cs()
    for stalk in (32, 0, 32, 0):
      cs.update_hw1_driver_mode(False, 0, stalk=stalk)
    cs.update_hw1_driver_mode(True, 0)
    for _ in range(200):
      cs.update_hw1_driver_mode(True, 0)
    assert cs.update_hw1_driver_mode(True, 1) == "blocked"  # late factory command
    ret = cs.update_legacy(self._parsers(steering_type=0, cruise=2))  # type 1 gone, latch remains
    assert ret.invalidLkasSetting and cs.hw1_driver_mode == "blocked" and not ret.cruiseState.enabled
    ret = cs.update_legacy(self._parsers(steering_type=0, cruise=0))  # cruise off clears both
    assert not ret.invalidLkasSetting and cs.hw1_driver_mode == "off"

  def test_hw1_diagnostic_logging_edges_only(self):
    with patch("opendbc.car.tesla.carstate.carlog") as log:
      cs = self._cs()
      for _ in range(10):
        cs.update_hw1_driver_mode(False, 0)
      assert log.warning.call_count == 0  # never per frame
      cs.update_hw1_driver_mode(True, 0)  # off -> pending
      for _ in range(10):
        cs.update_hw1_driver_mode(True, 0)
      assert log.warning.call_count == 1
      parsers = self._parsers(cruise=0)
      parsers[Bus.chassis].vl["EPAS_sysStatus"]["EPAS_eacStatus"] = 1
      cs.update_legacy(parsers)  # initial EAC + pending -> off
      for _ in range(10):
        cs.update_legacy(parsers)
      assert log.warning.call_count == 3
      parsers[Bus.chassis].vl["EPAS_sysStatus"]["EPAS_eacStatus"] = 3
      parsers[Bus.chassis].vl["EPAS_sysStatus"]["EPAS_eacErrorCode"] = 4
      assert cs.update_legacy(parsers).steerFaultPermanent  # EAC transition, fault handling unchanged
      cs.update_legacy(parsers)
      assert log.warning.call_count == 4


def _hw1_ci(alpha_long=False, sdm1=True):
  fingerprint = gen_empty_fingerprint()
  if sdm1:
    fingerprint[0][0x201] = 5
  CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, fingerprint, [], alpha_long, False, False)
  return CP, CarInterface(CP)


def _hw1_frame(**overrides):
  # One complete, sane HW1 CAN frame set: car on bus 0, Autopilot camera on bus 2
  v = {"speed": 72.0, "cruise": 2, "brake": 1, "gas": 0.0, "gear": 4, "angle": 10.0, "rate": 20.0, "torque": 0.0,
       "hands": 0, "eac": 1, "err": 0, "door": 0, "belt": 1, "blink": 0, "hold": 1, "acc": 4, "steer_type": 0,
       "aeb": 0, "counter": 3, "digital": 60, "units": 0, "stalk": 0} | overrides
  p = CANPacker("tesla_can")
  msgs = [
    p.make_can_msg("ESP_B", 0, {"ESP_vehicleSpeed": v["speed"]}),
    p.make_can_msg("DI_torque1", 0, {"DI_pedalPos": v["gas"]}),
    p.make_can_msg("DI_torque2", 0, {"DI_gear": v["gear"], "DI_vehicleSpeed": 40.0}),
    p.make_can_msg("BrakeMessage", 0, {"driverBrakeStatus": v["brake"]}),
    p.make_can_msg("EPAS_sysStatus", 0, {"EPAS_internalSAS": v["angle"], "EPAS_handsOnLevel": v["hands"], "EPAS_eacStatus": v["eac"],
                                         "EPAS_eacErrorCode": v["err"], "EPAS_torsionBarTorque": v["torque"]}),
    p.make_can_msg("STW_ANGLHP_STAT", 0, {"StW_AnglHP_Spd": v["rate"]}),
    p.make_can_msg("DI_state", 0, {"DI_cruiseState": v["cruise"], "DI_speedUnits": v["units"],
                                   "DI_digitalSpeed": v["digital"], "DI_vehicleHoldState": v["hold"]}),
    p.make_can_msg("GTW_carState", 0, {"DOOR_STATE_FL": v["door"], "BC_indicatorLStatus": v["blink"]}),
    p.make_can_msg("SDM1", 0, {"SDM_bcklDrivStatus": v["belt"]}),
    p.make_can_msg("RCM_status", 0, {"RCM_buckleDriverStatus": v["belt"]}),
    p.make_can_msg("DAS_control", 2, {"DAS_accState": v["acc"], "DAS_aebEvent": v["aeb"], "DAS_controlCounter": v["counter"]}),
    p.make_can_msg("DAS_steeringControl", 2, {"DAS_steeringControlType": v["steer_type"]}),
    p.make_can_msg("STW_ACTN_RQ", 0, {"SpdCtrlLvr_Stat": v["stalk"]}),
  ]
  return [CanData(*m) for m in msgs]


def _drive(ci, frames, settle=160, arm=True):
  # The lazy parsers only track a message once carstate has read it, so the first frame registers them.
  # Double down first (comma command), then settle past the 1.5 s decision window.
  cs = None
  prefix = [_hw1_frame(cruise=0, stalk=st) for st in (32, 0, 32, 0)] if arm else []
  for frame in [frames[0], *prefix, *frames, *([frames[-1]] * settle)]:
    ci._test_t = getattr(ci, "_test_t", 0) + int(1e7)
    cs = ci.update([(ci._test_t, frame)])
  return cs


def _decode(sends):
  parser = CANParser("tesla_can", [("DAS_steeringControl", 50), ("DAS_control", 25)], 0)
  parser.update([(0, [CanData(*s) for s in sends])])
  return parser.vl


class TestTeslaHW1SimulatedCAN(unittest.TestCase):
  def test_carstate_end_to_end(self):
    _, ci = _hw1_ci()
    cs = _drive(ci, [_hw1_frame()])
    assert cs.canValid and not cs.canTimeout
    assert cs.vEgoRaw == 20.0 and cs.gearShifter == structs.CarState.GearShifter.drive
    assert abs(cs.steeringAngleDeg + 10.0) < 0.01 and cs.steeringRateDeg == -20.0  # CAN sign flipped to openpilot's
    assert cs.cruiseState.enabled and cs.cruiseState.available and not cs.accFaulted
    assert abs(cs.cruiseState.speed - 60 * 0.44704) < 0.01
    assert not (cs.brakePressed or cs.gasPressed or cs.doorOpen or cs.seatbeltUnlatched or cs.standstill or cs.invalidLkasSetting)

  def test_driver_inputs_and_faults(self):
    cases = [
      ({"brake": 2}, "brakePressed"), ({"gas": 20.0}, "gasPressed"), ({"door": 1}, "doorOpen"),
      ({"belt": 0}, "seatbeltUnlatched"), ({"blink": 1}, "leftBlinker"), ({"aeb": 1}, "stockAeb"),
      ({"steer_type": 2}, "stockLkas"),
      ({"hands": 3}, "steeringDisengage"), ({"eac": 0, "err": 9}, "steeringDisengage"),
      ({"eac": 3}, "steerFaultPermanent"), ({"eac": 0}, "steerFaultTemporary"), ({"cruise": 5}, "accFaulted"),
    ]
    for overrides, field in cases:
      _, ci = _hw1_ci()
      assert getattr(_drive(ci, [_hw1_frame(**overrides)]), field), (overrides, field)
    for cruise in range(16):  # undefined 4-bit states are never engaged, matching panda safety
      _, ci = _hw1_ci()
      assert _drive(ci, [_hw1_frame(cruise=cruise)]).cruiseState.enabled == (cruise in (2, 3, 4, 6, 7)), cruise
    _, ci = _hw1_ci(sdm1=False)  # seatbelt falls back to RCM_status without SDM1
    assert _drive(ci, [_hw1_frame(belt=0)]).seatbeltUnlatched

  def test_autopark(self):
    for acc in (5, 6, 7, 11):  # APC_BACKWARD/FORWARD/COMPLETE/SELFPARK_START, before cruise engages
      _, ci = _hw1_ci()
      cs = _drive(ci, [_hw1_frame(cruise=0, acc=acc), _hw1_frame(cruise=2, acc=acc)])
      assert not cs.cruiseState.enabled, acc  # no engagement, and no cancel spam at stock Autopark
      assert _drive(ci, [_hw1_frame(cruise=2, acc=4)]).cruiseState.enabled, acc  # clears when Autopark ends
    _, ci = _hw1_ci()  # an APC state appearing while cruise is already engaged does not latch
    assert _drive(ci, [_hw1_frame(cruise=2, acc=4), _hw1_frame(cruise=2, acc=6)]).cruiseState.enabled

  def test_stale_everything_faults(self):
    _, ci = _hw1_ci()
    assert _drive(ci, [_hw1_frame()]).canValid
    cs = None
    for i in range(8):  # every bus goes silent
      cs = ci.update([(int((30 + i) * 1e9), [])])
    assert not cs.canValid and cs.canTimeout
    _, ci = _hw1_ci()  # one message (the camera's steering) never arrives
    frame = [m for m in _hw1_frame() if m[0] != 0x488]
    assert not _drive(ci, [frame] * 6, arm=False).canValid

  def test_steering_only_default_and_cancel(self):
    CP, ci = _hw1_ci()
    assert not CP.openpilotLongitudinalControl
    _drive(ci, [_hw1_frame(counter=3)])
    cc = structs.CarControl()
    cc.latActive = True
    cc.actuators.steeringAngleDeg = 5.0
    sends = [s for _ in range(8) for s in ci.apply(cc.as_reader(), int(4e9))[1]]
    assert {s[0] for s in sends} == {0x488}  # stock TACC keeps speed: no DAS_control, no APS_eacMonitor
    assert [s[1][2] & 0xF for s in sends] == [0, 1, 2, 3]  # 50 Hz counter
    for addr, dat, _ in sends:  # Tesla checksum over the address bytes and all but the checksum byte
      assert dat[3] == ((addr & 0xFF) + (addr >> 8) + sum(dat[:3])) & 0xFF
    assert _decode(sends)["DAS_steeringControl"]["DAS_steeringControlType"] == 1

    cc.cruiseControl.cancel = True
    cancel = [s for s in ci.apply(cc.as_reader(), int(4e9))[1] if s[0] == 0x2B9]
    vl = _decode(cancel)["DAS_control"]
    assert vl["DAS_accState"] == 13 and vl["DAS_accelMin"] == 0 and vl["DAS_accelMax"] == 0
    assert vl["DAS_controlCounter"] == 4  # stock counter + 1, so the DI takes it over the forwarded frame
    assert cancel[0][1][7] == (0xB9 + 0x02 + sum(cancel[0][1][:7])) & 0xFF

  def test_hands_on_blocks_steering_command(self):
    _, ci = _hw1_ci()
    _drive(ci, [_hw1_frame(hands=3)])
    cc = structs.CarControl()
    cc.latActive = True
    cc.actuators.steeringAngleDeg = 5.0
    sends = ci.apply(cc.as_reader(), int(4e9))[1]
    assert _decode(sends)["DAS_steeringControl"]["DAS_steeringControlType"] == 0

  def test_longitudinal_opt_in_command(self):
    CP, ci = _hw1_ci(alpha_long=True)
    assert CP.openpilotLongitudinalControl
    _drive(ci, [_hw1_frame()])
    cc = structs.CarControl()
    cc.latActive = cc.longActive = True
    cc.actuators.accel = -9.0  # beyond the limits: clipped, never sent raw
    sends = [s for _ in range(4) for s in ci.apply(cc.as_reader(), int(4e9))[1] if s[0] == 0x2B9]
    vl = _decode(sends)["DAS_control"]
    assert vl["DAS_accState"] == 4 and abs(vl["DAS_accelMin"] + 3.48) < 0.02 and vl["DAS_accelMax"] == 0
    assert vl["DAS_setSpeed"] == 0 and vl["DAS_aebEvent"] == 0  # braking: no set speed, never an AEB event

  def test_factory_and_pending_send_nothing_useful(self):
    _, ci = _hw1_ci(alpha_long=True)
    cs = _drive(ci, [_hw1_frame(steer_type=0)], settle=0)
    assert not cs.cruiseState.enabled  # pending: comma not engaged
    cc = structs.CarControl()
    cc.latActive = cc.longActive = True
    sends = [s for _ in range(8) for s in ci.apply(cc.as_reader(), int(4e9))[1]]
    assert {s[0] for s in sends} == {0x488}
    assert _decode(sends)["DAS_steeringControl"]["DAS_steeringControlType"] == 0

    _, ci = _hw1_ci(alpha_long=True)
    cs = _drive(ci, [_hw1_frame(steer_type=0)], arm=False)
    assert not cs.cruiseState.enabled and not cs.invalidLkasSetting  # regular pull: Tesla only
    assert [s for _ in range(8) for s in ci.apply(cc.as_reader(), int(4e9))[1]] == []

  def test_off_and_factory_send_nothing_hw1_only(self):
    cc = structs.CarControl()
    cc.latActive = cc.longActive = True
    cc.cruiseControl.cancel = True  # even a cancel must not break the stock car
    for alpha_long in (False, True):
      _, ci = _hw1_ci(alpha_long=alpha_long)
      _drive(ci, [_hw1_frame(cruise=0)], settle=10, arm=False)
      assert ci.CS.hw1_driver_mode == "off"
      assert [s for _ in range(8) for s in ci.apply(cc.as_reader(), int(4e9))[1]] == [], alpha_long
      _, ci = _hw1_ci(alpha_long=alpha_long)
      _drive(ci, [_hw1_frame(steer_type=0)], arm=False)  # regular pull: factory
      assert ci.CS.hw1_driver_mode == "factory"
      assert [s for _ in range(8) for s in ci.apply(cc.as_reader(), int(4e9))[1]] == [], alpha_long
    # HW2/HW3 CarState also carries hw1_driver_mode="off"; it must never silence them
    for car in (CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_X_HW2, CAR.TESLA_MODEL_S_HW3):
      ci = CarInterface(CarInterface.get_params(car, gen_empty_fingerprint(), [], False, True, False))
      assert ci.CS.hw1_driver_mode == "off"
      sends = [s for _ in range(8) for s in ci.apply(cc.as_reader(), int(4e9))[1]]
      assert sends, car  # their ordinary steering/longitudinal traffic, unchanged

  def test_radar_real_frames(self):
    CP, _ = _hw1_ci()
    ri = RadarInterface(CP)
    p = CANPacker("tesla_radar_bosch_generated")

    def radar_frame(t, points, dirty=0, hw_fail=0):
      msgs = [p.make_can_msg("TeslaRadarSguInfo", 1, {"RADC_HWFail": hw_fail, "RADC_SensorDirty": dirty})]
      for i in range(32):
        tracked, dist, lat, speed, prob, index_b = points.get(i, (0, 0, 0, 0, 0, 0))
        msgs.append(p.make_can_msg(f"RadarPoint{i}_A", 1, {"Tracked": tracked, "LongDist": dist, "LatDist": lat,
                                                            "LongSpeed": speed, "ProbExist": prob, "Index": 0}))
        msgs.append(p.make_can_msg(f"RadarPoint{i}_B", 1, {"Index2": index_b}))
      return ri.update([(int(t * 1e9), [CanData(*m) for m in msgs])])

    rd = radar_frame(0.1, {3: (1, 40.0, 1.5, -2.0, 90.0, 0), 7: (1, 80.0, -3.0, 1.0, 90.0, 1), 9: (1, 30.0, 0.0, 0.0, 10.0, 0)})
    assert not rd.errors.radarFault and not rd.errors.canError
    assert len(rd.points) == 1  # point 7's A/B are different cycles, point 9 is too improbable
    assert (rd.points[0].dRel, rd.points[0].yRel, rd.points[0].vRel) == (40.0, 1.5, -2.0)
    assert len(radar_frame(0.2, {}).points) == 0  # untracked points are dropped, not kept
    assert radar_frame(0.3, {}, dirty=1).errors.radarFault
    assert radar_frame(0.4, {}, hw_fail=1).errors.radarFault

  def test_fingerprint_and_bus_isolation(self):
    for fw in FW_VERSIONS[CAR.TESLA_MODEL_S_HW1][(Ecu.eps, 0x730, None)]:
      assert re.match(FW_QUERY_CONFIG.fw_version_regex, fw), fw
    fingerprint = gen_empty_fingerprint()
    fingerprint[1][0x201] = 5  # SDM1's address on the radar bus is not SDM1
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, fingerprint, [], False, False, False)
    assert CP.flags & TeslaLegacyParams.NO_SDM1.value
    # A HW3 candidate built first must not leave HW1 parsing its radar on bus 5
    CarInterface(CarInterface.get_params(CAR.TESLA_MODEL_S_HW3, gen_empty_fingerprint(), [], False, False, False))
    CP, _ = _hw1_ci()
    assert CANBUS.radar == 1 and RadarInterface(CP).rcp.bus == 1

  def test_hw1_specs_and_radar_decisions(self):
    CP, ci = _hw1_ci()
    assert CP.steerRatio == 14.0 and ci.CC.VM.sR == 14.0  # S learned value, limiter follows it
    assert not CP.radarUnavailable  # no 0x199 in fingerprint: fault, never vision-only longitudinal
    assert {st.frequency for st in RadarInterface(CP).rcp.message_states.values()} == {10}
    # X HW1 is untested: shared safety/longitudinal gating, but no borrowed S steer ratio
    for fw in FW_VERSIONS[CAR.TESLA_MODEL_X_HW1][(Ecu.eps, 0x730, None)]:
      assert re.match(FW_QUERY_CONFIG.fw_version_regex, fw), fw
    CP = CarInterface.get_params(CAR.TESLA_MODEL_X_HW1, gen_empty_fingerprint(), [], False, False, False)
    assert CP.steerRatio == 15.0 and CarInterface(CP).CC.VM.sR == 15.0 and not CP.radarUnavailable
    assert CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.FLAG_HW1.value
