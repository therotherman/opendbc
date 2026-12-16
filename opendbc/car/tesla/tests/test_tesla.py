import re
import unittest
from collections import defaultdict
from unittest.mock import patch

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.fingerprints import FW_VERSIONS
from opendbc.car.tesla.radar_interface import RADAR_START_ADDR, RadarInterface
from opendbc.car.tesla.values import CAR, TeslaSafetyFlags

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
    self.frames = [None, None, frame]
    assert ri.update([(0, [])]) is None  # startup grace
    assert ri.update([(3_000_000_000, [])]).errors.canError  # never arrived
    assert ri.update([(3_100_000_000, [])]) is frame  # a real frame recovers it


class _FakeParser:
  def __init__(self):
    self.vl = defaultdict(lambda: defaultdict(float))


class TestTeslaHW1CarState(unittest.TestCase):
  def _update(self, steering_type=0, hold=1, speed_kph=50.0, cruise=2):
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, False)
    parsers = {b: _FakeParser() for b in (Bus.party, Bus.ap_party, Bus.pt, Bus.ap_pt, Bus.chassis)}
    parsers[Bus.ap_party].vl["DAS_steeringControl"]["DAS_steeringControlType"] = steering_type
    parsers[Bus.chassis].vl["DI_state"]["DI_vehicleHoldState"] = hold
    parsers[Bus.chassis].vl["DI_state"]["DI_cruiseState"] = cruise
    parsers[Bus.chassis].vl["ESP_B"]["ESP_vehicleSpeed"] = speed_kph
    return CarState(CP).update_legacy(parsers)

  def test_stock_autosteer_conflict(self):
    assert not self._update(steering_type=0).invalidLkasSetting  # TACC alone
    assert self._update(steering_type=1).invalidLkasSetting      # stock ANGLE_CONTROL
    assert not self._update(steering_type=2).invalidLkasSetting  # LKAS has its own event
    assert not self._update(steering_type=3).invalidLkasSetting  # emergency lane keep

  def test_hold_and_standstill(self):
    assert self._update(hold=3).brakeHoldActive
    assert not self._update(hold=1).brakeHoldActive
    assert not self._update(hold=5).parkingBrake  # no verified EPB state, never invented
    stopped = self._update(speed_kph=0.0, cruise=2)
    assert stopped.standstill and not stopped.cruiseState.standstill  # see carstate.py: resume deadlock
    assert not self._update(speed_kph=50.0, cruise=2).standstill
