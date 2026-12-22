#!/usr/bin/env python3
"""Safety tests for pre-AP Model S (SAFETY_TESLA + TESLA_FLAG_PREAP=32).

Covers the S1 hardening list: 0x214 controls_allowed gate, 0x2B9 removed,
stalk cancel echo counter+timing, EPAS 0x370 RX checksum/counter, gear
init unknown + fresh Drive, pedal TX bus restriction, and GTW radar
emulation rx_all gating (radar flag + ignition, fixed table only).
"""
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

FLAG_PREAP = 32
FLAG_PEDAL = 1
FLAG_RADAR = 2
FLAG_STALK_ACC = 8


def msg(addr, bus, dat):
  return libsafety_py.make_CANPacket(addr, bus, bytes(dat))


def epas_msg(counter=0, hands=0, eac_status=1, eac_error=0, angle_raw=8192, bad_checksum=False):
  dat = bytearray(8)
  dat[2] = (eac_error & 0xF) << 4
  dat[4] = ((hands & 0x3) << 6) | ((angle_raw >> 8) & 0x3F)
  dat[5] = angle_raw & 0xFF
  dat[6] = ((eac_status & 0x7) << 5) | (counter & 0xF)
  dat[7] = (0x70 + 0x03 + sum(dat[:7])) & 0xFF
  if bad_checksum:
    dat[7] ^= 0xFF
  return msg(0x370, 0, dat)


def gear_msg(gear=4):
  dat = bytearray(6)
  dat[1] = (gear & 0x7) << 4
  return msg(0x118, 0, dat)


def doors_msg(open_=False):
  dat = bytearray(8)
  if open_:
    dat[1] = 1 << 4  # DOOR_STATE_FL = OPEN
  return msg(0x318, 0, dat)


def stalk_msg(lever, counter):
  dat = bytearray(8)
  dat[0] = lever & 0x3F
  dat[6] = counter & 0xF
  return msg(0x45, 0, dat)


def ignition_msg(on=True, counter=0, bus=0):
  dat = bytearray(8)
  dat[0] = 1 if on else 0  # GTW_driveRailReq
  dat[6] = counter & 0xF
  return msg(0x348, bus, dat)


class TestTeslaPreapSafety(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = FLAG_PREAP

  _stalk_counter = 0

  def _engage(self, t=1_000_000):
    self.safety.set_timer(t)
    self._rx(gear_msg(4))
    self._rx(doors_msg(False))
    # real stalk counter increments every frame; idle then pull
    self._stalk_counter = (self._stalk_counter + 1) % 16
    self._rx(stalk_msg(0, self._stalk_counter))
    self._stalk_counter = (self._stalk_counter + 1) % 16
    self._rx(stalk_msg(2, self._stalk_counter))  # RWD pull
    self.assertTrue(self.safety.get_controls_allowed())

  # --- engagement gating ---

  def test_engage_requires_fresh_drive_and_doors_seen(self):
    # gear unknown at init: stalk pull does not engage
    self.safety.set_timer(1_000_000)
    self._rx(stalk_msg(2, 1))
    self.assertFalse(self.safety.get_controls_allowed())
    # Drive seen but doors never seen: no engage
    self._rx(gear_msg(4))
    self._rx(stalk_msg(0, 2))
    self._rx(stalk_msg(2, 3))
    self.assertFalse(self.safety.get_controls_allowed())
    # doors seen closed + fresh Drive: engage
    self._rx(doors_msg(False))
    self._rx(stalk_msg(0, 4))
    self._rx(stalk_msg(2, 5))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_engage_stale_gear_no_engage(self):
    self.safety.set_timer(1_000_000)
    self._rx(gear_msg(4))
    self._rx(doors_msg(False))
    self.safety.set_timer(1_000_000 + 600_000)  # gear 600ms old
    self._rx(stalk_msg(2, 1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_leave_drive_and_door_open_exit(self):
    self._engage()
    self._rx(gear_msg(1))  # Park
    self.assertFalse(self.safety.get_controls_allowed())
    self._engage(t=2_000_000)
    self._rx(doors_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cancel_echo_counter_and_timing(self):
    self._engage(t=1_000_000)
    # same counter as engage frame: echo, ignored even after window
    self.safety.set_timer(2_000_000)
    self._rx(stalk_msg(1, self._stalk_counter))
    self.assertTrue(self.safety.get_controls_allowed())
    # fresh counter but inside 600ms echo window: ignored
    self._engage(t=3_000_000)
    self.safety.set_timer(3_300_000)
    self._rx(stalk_msg(1, 7))
    self.assertTrue(self.safety.get_controls_allowed())
    # held cancel with fresh counter after window: cancels
    self.safety.set_timer(3_700_000)
    self._rx(stalk_msg(1, 8))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_held_stalk_does_not_extend_echo_window(self):
    self.safety.set_timer(1_000_000)
    self._rx(gear_msg(4))
    self._rx(doors_msg(False))
    self._rx(stalk_msg(2, 1))
    self.assertTrue(self.safety.get_controls_allowed())
    # holding RWD with fresh counters must not refresh engage timestamp
    for i, t in enumerate((1_300_000, 1_500_000)):
      self.safety.set_timer(t)
      self._rx(stalk_msg(2, 2 + i))
    self.safety.set_timer(1_650_000)  # >600ms after first pull
    self._rx(stalk_msg(1, 5))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_steering_disengage(self):
    for hands, eac_status, eac_error, should in (
        (3, 1, 0, True), (2, 1, 0, False), (0, 0, 6, True), (0, 0, 9, True),
        (0, 0, 5, False), (0, 1, 9, False)):
      self._reset_safety_hooks()
      self.safety.init_tests()
      self._engage()
      self._rx(epas_msg(counter=1, hands=hands, eac_status=eac_status, eac_error=eac_error))
      self.assertEqual(not should, self.safety.get_controls_allowed(), (hands, eac_status, eac_error))

  # --- RX checksum / counter (0x370) ---

  def test_epas_checksum_enforced(self):
    self._engage()
    self.assertFalse(self._rx(epas_msg(counter=1, bad_checksum=True)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_epas_counter_enforced(self):
    self._engage()
    # repeated wrong counters accumulate to MAX_WRONG_COUNTERS and exit
    for _ in range(6):
      self._rx(epas_msg(counter=5))
    self.assertFalse(self.safety.get_controls_allowed())

  # --- TX gates ---

  def test_epas_control_gate(self):
    for mode, controls, should in ((0, False, True), (0, True, True),
                                   (1, False, False), (1, True, True),
                                   (2, True, False), (7, True, False)):
      self.safety.set_controls_allowed(controls)
      self.assertEqual(should, self._tx(msg(0x214, 0, [mode, 0, 0])), (mode, controls))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(msg(0x214, 2, [1, 0, 0])))  # wrong bus

  def test_das_control_never_allowed(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(msg(0x2B9, 0, bytes(8))))
    self.assertFalse(self._tx(msg(0x2B9, 2, bytes(8))))

  def test_steering_control_gate(self):
    def steer(enabled, angle_can=16384):
      dat = bytearray(4)
      dat[0] = (angle_can >> 8) & 0x7F
      dat[1] = angle_can & 0xFF
      dat[2] = (1 if enabled else 0) << 6
      return msg(0x488, 0, dat)
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(steer(False)))
    self.assertFalse(self._tx(steer(True)))
    self.safety.set_controls_allowed(True)
    self._rx(epas_msg(counter=1))
    self.assertTrue(self._tx(steer(True)))
    # invalid control types
    dat = bytearray(4)
    dat[0] = 0x40
    dat[2] = 2 << 6
    self.assertFalse(self._tx(msg(0x488, 0, dat)))

  def test_fwd_blocked(self):
    for bus in (0, 2):
      for addr in (0x488, 0x214, 0x45, 0x108):
        self.assertEqual(-1, self.safety.safety_fwd_hook(bus, addr))

  def test_stalk_spoof_gates(self):
    def spoof(lever):
      return msg(0x45, 0, [lever] + [0] * 7)
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(spoof(1)))    # cancel always
    self.assertFalse(self._tx(spoof(16)))  # engage spoof needs controls
    self.assertFalse(self._tx(spoof(2)))   # MAIN never
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(spoof(16)))
    self.assertFalse(self._tx(spoof(32)))  # speed step needs stalk-ACC flag + cruise ENABLED
    self.assertFalse(self._tx(spoof(4)))
    self.assertFalse(self._tx(spoof(8)))


class TestTeslaPreapPedal(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = FLAG_PREAP | FLAG_PEDAL

  def _pedal_cmd(self, bus, enable, raw=450):
    dat = bytearray(6)
    dat[0] = (raw >> 8) & 0xFF
    dat[1] = raw & 0xFF
    dat[4] = 0x80 if enable else 0
    return msg(0x551, bus, dat)

  def test_pedal_bus_restricted_to_seen_bus(self):
    self.safety.set_controls_allowed(True)
    # interceptor not seen yet: fail closed on both buses
    self.assertFalse(self._tx(self._pedal_cmd(0, True)))
    self.assertFalse(self._tx(self._pedal_cmd(2, True)))
    # seen on bus 2
    self._rx(msg(0x552, 2, [0x01, 0xC2, 0, 0, 0, 0]))  # raw 450, not pressed
    self.assertFalse(self._tx(self._pedal_cmd(0, True)))
    self.assertTrue(self._tx(self._pedal_cmd(2, True)))
    # ENABLE=0 passthrough: near-zero only
    self.assertTrue(self._tx(self._pedal_cmd(2, False, raw=450)))
    self.assertFalse(self._tx(self._pedal_cmd(2, False, raw=900)))

  def test_pedal_enable_requires_longitudinal_allowed(self):
    self._rx(msg(0x552, 2, [0x01, 0xC2, 0, 0, 0, 0]))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._pedal_cmd(2, True)))
    self.safety.set_controls_allowed(True)
    self.safety.set_gas_pressed_prev(True)
    self.assertFalse(self._tx(self._pedal_cmd(2, True)))


class TestTeslaPreapPedalFlagOff(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = FLAG_PREAP

  def test_pedal_blocked_without_flag(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(msg(0x551, 0, [0x01, 0xC2, 0, 0, 0x80, 0])))
    self.assertFalse(self._tx(msg(0x551, 2, [0x01, 0xC2, 0, 0, 0x80, 0])))


class TestTeslaPreapStalkAcc(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = FLAG_PREAP | FLAG_STALK_ACC

  def test_speed_steps_rate_limited_and_cruise_gated(self):
    def spoof(lever):
      return msg(0x45, 0, [lever] + [0] * 7)
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(1_000_000)
    # cruise not ENABLED yet
    self.assertFalse(self._tx(spoof(32)))
    dat = bytearray(8)
    dat[1] = 2 << 4  # DI_cruiseState ENABLED
    self._rx(msg(0x368, 0, dat))
    self.assertTrue(self._tx(spoof(32)))
    # rate limit 200ms
    self.safety.set_timer(1_100_000)
    self.assertFalse(self._tx(spoof(32)))
    self.safety.set_timer(1_250_000)
    self.assertTrue(self._tx(spoof(16)))  # +1 step while ENABLED
    # 5-unit detents never
    self.safety.set_timer(1_500_000)
    self.assertFalse(self._tx(spoof(4)))
    self.assertFalse(self._tx(spoof(8)))


class TestTeslaPreapGtw(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = FLAG_PREAP | FLAG_RADAR

  def _ignition_on(self):
    self._rx(ignition_msg(True, 0))
    self._rx(ignition_msg(True, 1))
    self.assertTrue(self.safety.get_tesla_preap_ignition())

  def test_gtw_requires_ignition(self):
    self._rx(msg(0x108, 0, bytes(8)))
    self.assertEqual(0, self.safety.get_tesla_preap_gtw_tx_count())
    self._ignition_on()
    self._rx(msg(0x108, 0, bytes(8)))
    self.assertEqual(1, self.safety.get_tesla_preap_gtw_tx_count())
    self.assertEqual(0x109, self.safety.get_tesla_preap_gtw_last_addr())

  def test_gtw_ignition_off_stops(self):
    self._ignition_on()
    self._rx(ignition_msg(False, 2))
    self.assertFalse(self.safety.get_tesla_preap_ignition())
    self._rx(msg(0x108, 0, bytes(8)))
    self.assertEqual(0, self.safety.get_tesla_preap_gtw_tx_count())

  def test_gtw_fixed_table_only(self):
    self._ignition_on()
    # wrong length, wrong bus, unknown address: no forwarding
    self._rx(msg(0x108, 0, bytes(6)))
    self._rx(msg(0x108, 2, bytes(8)))
    self._rx(msg(0x123, 0, bytes(8)))
    self._rx(msg(0x488, 0, bytes(4)))
    self.assertEqual(0, self.safety.get_tesla_preap_gtw_tx_count())
    # synthetic pair: ESP_115h (6 bytes) -> 0x129 + 0x1A9
    self._rx(msg(0x115, 0, bytes(6)))
    self.assertEqual(2, self.safety.get_tesla_preap_gtw_tx_count())
    self.assertEqual(0x1A9, self.safety.get_tesla_preap_gtw_last_addr())

  def test_gtw_relay_malfunction_blocks(self):
    self._ignition_on()
    self.safety.set_relay_malfunction(True)
    self._rx(msg(0x108, 0, bytes(8)))
    self.assertEqual(0, self.safety.get_tesla_preap_gtw_tx_count())


class TestTeslaPreapGtwFlagOff(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = FLAG_PREAP

  def test_gtw_requires_radar_flag(self):
    self._rx(ignition_msg(True, 0))
    self._rx(ignition_msg(True, 1))
    self._rx(msg(0x108, 0, bytes(8)))
    self.assertEqual(0, self.safety.get_tesla_preap_gtw_tx_count())


class TestTeslaModernNoGtw(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = 0

  def test_modern_tesla_no_gtw_no_preap_tx(self):
    self._rx(ignition_msg(True, 0))
    self._rx(ignition_msg(True, 1))
    self._rx(msg(0x108, 0, bytes(8)))
    self.assertEqual(0, self.safety.get_tesla_preap_gtw_tx_count())
    self.assertFalse(self.safety.get_tesla_preap_ignition())


class TestTeslaLegacyIgnition(common.CanIgnitionSafetyTest):
  DBC = "tesla_preap"
  IGNITION_VALUES = range(2)
  IGNITION_ON_VALUES = {1}  # GTW_driveRailReq
  IGNITION_COUNTER_MOD = 16
  IGNITION_BUSES = (0, 1)

  def _ignition_msg(self, value, counter=None, bus=0):
    return ignition_msg(bool(value), counter or 0, bus)


if __name__ == "__main__":
  unittest.main()
